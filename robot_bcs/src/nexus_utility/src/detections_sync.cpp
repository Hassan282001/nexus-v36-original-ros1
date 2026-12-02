#include "detections_sync.h"

template <typename T, typename FwdIt>
void append(FwdIt src_begin, FwdIt src_end, std::vector<T> &dst)
{
    dst.reserve(dst.size() + std::distance(src_begin, src_end));
    // capacity checks might slow the loop inside `insert` down
    dst.insert(dst.end(), src_begin, src_end);
}

DetectionsSync::DetectionsSync(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{
    m_pnh.param<bool>("velocity_projection", m_velocity_projection, false);

    std::string velocity_project_setting;
    m_pnh.param<std::string>("velocity_project_setting", velocity_project_setting, "v_except_z");

    setProjectionSetting(velocity_project_setting);

    m_pnh.param<bool>("approx_time", approx_time_, true);

    m_pnh.param<double>("time_to_wait", _time_to_wait, 10);
    m_pnh.param<bool>("check_time", _check_time, false);

    m_pnh.param<bool>("image_mode", image_mode, false);

    int queueSize;
    m_pnh.param<int>("queue_size", queueSize, 120);

    double max_interval_duration;
    m_pnh.param<double>("max_interval_duration", max_interval_duration, 5.0);

    odom_sub_.subscribe(m_nh, "odom_topic", 1);

    sync_pub_weed_ = m_nh.advertise<nexus_msgs::objectPoints>("sync_measurement_weed", 1);
    sync_pub_crop_ = m_nh.advertise<nexus_msgs::objectPoints>("sync_measurement_crop", 1);

    odom_repub_ = m_nh.advertise<nav_msgs::Odometry>("odom_repub_topic", 1);

    object_subscriber_.subscribe(m_nh, "measurement_topic", 1);

    m_pnh.param<std::string>("base_frame", m_base_frame, "base_footprint");
    m_pnh.param<std::string>("camera_frame", m_camera_frame, "");

    if (image_mode)
    {

        it_.reset(new image_transport::ImageTransport(m_nh));
        image_transport::TransportHints hints("compressed", ros::TransportHints(), m_pnh);

        image_subscriber_.subscribe(*it_, "image_topic", 1, hints);
    }

    m_pnh.param<bool>("debug", p_debug, false);
    m_pnh.param<bool>("paused", paused, true);

    if (p_debug)
    {
        m_detections_stamps_pub = m_nh.advertise<nexus_action_service_definition::floatArray>("detection_sync_stamps", 1);
    }

    m_cam_info_sub = m_nh.subscribe("camera_info_topic", 1, &DetectionsSync::cameraInfoCb, this);
    while (!(m_camera_info.has_value()))
    {
        ROS_WARN_THROTTLE(1, "[DetectionsSync::DetectionsSync]: Waiting for camera info...");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        ros::spinOnce();
    }
    
    if (image_mode)
    {
        image_repub_ = it_->advertise("image_repub_topic", 1);

        if (approx_time_)
        {
            approx_sync_image_ = std::make_unique<message_filters::Synchronizer<MyApproximateSyncImagePolicy>>(MyApproximateSyncImagePolicy(queueSize), object_subscriber_, odom_sub_, image_subscriber_);
            approx_sync_image_->setMaxIntervalDuration(ros::Duration(max_interval_duration));
            approx_sync_image_->registerCallback(boost::bind(&DetectionsSync::syncDetectionsImageCb, this, _1, _2, _3));
        }
        else
        {
            exact_sync_image_ = std::make_unique<message_filters::Synchronizer<MyExactSyncImagePolicy>>(MyExactSyncImagePolicy(queueSize), object_subscriber_, odom_sub_, image_subscriber_);
            exact_sync_image_->setMaxIntervalDuration(ros::Duration(max_interval_duration));
            exact_sync_image_->registerCallback(boost::bind(&DetectionsSync::syncDetectionsImageCb, this, _1, _2, _3));
        }
    }
    else
    {
        if (approx_time_)
        {
            approx_sync_ = std::make_unique<message_filters::Synchronizer<MyApproximateSyncPolicy>>(MyApproximateSyncPolicy(queueSize), object_subscriber_, odom_sub_);
            approx_sync_->setMaxIntervalDuration(ros::Duration(max_interval_duration));
            approx_sync_->registerCallback(boost::bind(&DetectionsSync::syncDetectionsCb, this, _1, _2));
        }
        else
        {
            // TODO max_interval_duration is not used here, why
            exact_sync_ = std::make_unique<message_filters::Synchronizer<MyExactSyncPolicy>>(MyExactSyncPolicy(queueSize), object_subscriber_, odom_sub_);
            exact_sync_->registerCallback(boost::bind(&DetectionsSync::syncDetectionsCb, this, _1, _2));
        }
    }

    m_service_pause = m_nh.advertiseService("pause_detections", &DetectionsSync::pauseDetectionsCB, this);
    m_weeding_state_subscriber = m_nh.subscribe("weeding_state", 1, &DetectionsSync::weedingStateCB, this);
    

    ROS_INFO("[DetectionsSync]: DetectionsSync Initialized!\n");
}

DetectionsSync::~DetectionsSync()
{

}


void DetectionsSync::cameraInfoCb(const sensor_msgs::CameraInfo &msg)
{
    m_camera_info = std::make_optional(msg);
    m_cam_info_sub.shutdown();
}


void DetectionsSync::weedingStateCB(const std_msgs::Bool& msg)
{
    paused = !msg.data;
    m_weeding_state_subscriber.shutdown();
}

bool DetectionsSync::pauseDetectionsCB(nexus_action_service_definition::pause::Request &rqt, nexus_action_service_definition::pause::Response &resp)
{
    paused = rqt.pause;
    return true;
}


void DetectionsSync::projectVelocity(std::vector<nexus_msgs::objectPoint> &msg, const nav_msgs::Odometry::ConstPtr &odom, const double &dt)
{

    Eigen::VectorXd lin_vel(3);
    Eigen::VectorXd ang_vel(3);

    if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_EXCEPT_Z)
    {
        lin_vel << odom->twist.twist.linear.x, odom->twist.twist.linear.y, 0;
        ang_vel << odom->twist.twist.angular.x, odom->twist.twist.angular.y, odom->twist.twist.angular.z;
    }
    else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_FULL)
    {
        lin_vel << odom->twist.twist.linear.x, odom->twist.twist.linear.y, odom->twist.twist.linear.z;
        ang_vel << odom->twist.twist.angular.x, odom->twist.twist.angular.y, odom->twist.twist.angular.z;
    }
    else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_YAW)
    {
        lin_vel << odom->twist.twist.linear.x, 0, 0;
        ang_vel << 0, 0, odom->twist.twist.angular.z;
    }
    else if (m_velocity_projection_setting == VELOCITY_PROJECT_SETTING::V_X_Y_YAW)
    {
        lin_vel << odom->twist.twist.linear.x, odom->twist.twist.linear.y, 0;
        ang_vel << 0, 0, odom->twist.twist.angular.z;
    }

    if (lin_vel.isZero(0) && ang_vel.isZero(0))
    {
        return;
    }

    Eigen::VectorXd body_twist(6);
    body_twist << ang_vel(0) * dt, ang_vel(1) * dt, ang_vel(2) * dt, lin_vel(0) * dt, lin_vel(1) * dt, lin_vel(2) * dt;

    Eigen::MatrixXd V_robot = mr::MatrixExp6(mr::VecTose3(body_twist));

    for (auto &i : msg)
    {
        Eigen::VectorXd landmark_location(4);
        landmark_location << i.base[0], i.base[1], i.base[2], 1;
        landmark_location = mr::TransInv(V_robot) * landmark_location;
        i.base[0] = landmark_location(0);
        i.base[1] = landmark_location(1);
        i.base[2] = landmark_location(2);
    }
    return;
}

bool DetectionsSync::checkElapsed()
{
    if (_check_time)
    {
        _time_now = ros::Time::now();

        bool placeholder_false(false);
        if (_is_initialized_time_base.compare_exchange_strong(placeholder_false, true))
        {
            _time_initial = ros::Time::now();
        }

        double elapsed_s = _time_now.toSec() - _time_initial.toSec();
        if (elapsed_s < _time_to_wait)
        {
            ROS_WARN("[DetectionsSync::checkElapsed]: Waiting for %f to elapse.", _time_to_wait);
            return false;
        }
    }

    _check_time = false;
    return true;
}

void DetectionsSync::separateCropWeed(const nexus_msgs::objectPoints &in, nexus_msgs::objectPoints &weed, nexus_msgs::objectPoints &crop)
{
    std::vector<nexus_msgs::objectPoint>::const_iterator it = in.boxes.begin();
    while (it != in.boxes.end())
    {
        if (it->class_name == 1)
        {
            append(std::make_move_iterator(it),
                   std::make_move_iterator(it + 1),
                   crop.boxes);
        }
        else if (it->class_name == 2)
        {
            append(std::make_move_iterator(it),
                   std::make_move_iterator(it + 1),
                   weed.boxes);
        }

        ++it;
    }
}

void DetectionsSync::translateDetectionToVector(nexus_msgs::objectPoint& object_point, uint16_t depth)
{
    double x_p = object_point.u - (m_camera_info->P[2]);
    double y_p = object_point.v - (m_camera_info->P[6]);

    double soil_depth = static_cast<double>(depth) * 0.001;
    object_point.soil[0] = soil_depth*x_p/(m_camera_info->P[0]);
    object_point.soil[1] = soil_depth*y_p/(m_camera_info->P[5]);
    object_point.soil[2] = soil_depth;

    object_point.cam = object_point.soil;

    geometry_msgs::PointStamped cam_pt;
    cam_pt.header.frame_id = m_camera_frame;
    cam_pt.header.stamp = ros::Time(0);
    cam_pt.point.x = object_point.soil[0];
    cam_pt.point.y = object_point.soil[1];
    cam_pt.point.z = object_point.soil[2];

    geometry_msgs::PointStamped base_pt;
    m_listener.transformPoint(m_base_frame, cam_pt, base_pt);

    object_point.base[0] = base_pt.point.x;
    object_point.base[1] = base_pt.point.y;
    object_point.base[2] = base_pt.point.z;
}

nexus_msgs::objectPoints DetectionsSync::translateToObjectPoints(const nexus_msgs::objectDetections::ConstPtr &msg1)
{
    
    nexus_msgs::objectPoints translated_detections;
    translated_detections.header = msg1->header;

    for (int i = 0; i < msg1->detections.size(); i++)
    {
        if (msg1->detections[i].depth != 0)
        {
            nexus_msgs::objectPoint object_point;
            object_point.u = static_cast<double>(msg1->detections[i].u);
            object_point.v = static_cast<double>(msg1->detections[i].v);
            //object_point.diameter = static_cast<double>(msg1->detections[i].diameter) * 0.001;
            object_point.class_name = msg1->detections[i].class_id;

            object_point.soil.resize(3);
            object_point.cam.resize(3);
            object_point.base.resize(3);
            translateDetectionToVector(object_point, msg1->detections[i].depth);
            translated_detections.boxes.push_back(object_point);

        }
    }

    return translated_detections;

}

void DetectionsSync::syncDetectionsCb(const nexus_msgs::objectDetections::ConstPtr &msg1, const nav_msgs::Odometry::ConstPtr &odom)
{
    if (_check_time)
    {
        if (!checkElapsed())
            return;
    }

    if (p_debug)
    {
        ROS_INFO("[DetectionsSync::syncDetectionsCb][DEBUG]: v: %f , o: %f", msg1->header.stamp.toSec(), odom->header.stamp.toSec());
    }

    if (paused) return;
    
    nexus_msgs::objectPoints translated_detections = translateToObjectPoints(msg1);

    if (m_velocity_projection)
    {
        double dt;
        dt = translated_detections.header.stamp.toSec() - odom->header.stamp.toSec();
        projectVelocity(translated_detections.boxes, odom, dt);

    }

    nexus_msgs::objectPoints weed, crop;
    weed.header = odom->header;
    crop.header = odom->header;

    separateCropWeed(translated_detections, weed, crop);

    sync_pub_weed_.publish(weed);
    sync_pub_crop_.publish(crop);

    odom_repub_.publish(*odom);

}

void DetectionsSync::syncDetectionsImageCb(const nexus_msgs::objectDetections::ConstPtr &msg1, const nav_msgs::Odometry::ConstPtr &odom, const sensor_msgs::ImageConstPtr &image_mid)
{
    if (_check_time)
    {
        if (!checkElapsed())
            return;
    }

    if (p_debug)
    {
        ROS_INFO("[DetectionsSync::syncDetectionsImageCb][DEBUG]: %f , %f , %f", msg1->header.stamp.toSec(), odom->header.stamp.toSec(), image_mid->header.stamp.toSec());
    }

    if (paused) return;
    
    nexus_msgs::objectPoints translated_detections = translateToObjectPoints(msg1);

    if (m_velocity_projection)
    {
        double dt;
        dt = translated_detections.header.stamp.toSec() - odom->header.stamp.toSec();
        projectVelocity(translated_detections.boxes, odom, dt);

    }

    nexus_msgs::objectPoints weed, crop;
    weed.header = odom->header;
    crop.header = odom->header;

    separateCropWeed(translated_detections, weed, crop);

    sync_pub_weed_.publish(weed);
    sync_pub_crop_.publish(crop);

    odom_repub_.publish(*odom);

    sensor_msgs::Image image_mod = *image_mid;
    image_mod.header.stamp = odom->header.stamp;
    image_repub_.publish(image_mod);
    
}
