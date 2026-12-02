#include "slam.h"

SLAMBASE::SLAMBASE(ros::NodeHandle &nh, ros::NodeHandle &pnh, bool test_mode) : m_nh(nh), m_pnh(pnh), m_test_mode(test_mode)
{
    read_params();
    m_stampCurrentUpdate = ros::Time(0);
    m_stampLastUpdate = ros::Time(0);
}

SLAMBASE::~SLAMBASE() {}

void SLAMBASE::read_params()
{
    m_pnh.param<bool>("image_mode", m_image_mode, false);
    m_pnh.getParam("camera_name", m_camera_name);

    if (!m_test_mode)
    {
        m_delta_setter_client = m_nh.serviceClient<nexus_delta_setter::getDeltaActivity>("get_delta_activity");
        bool ret;
        ROS_WARN("[SLAMBASE]: waiting for get_delta_activity service indefinitely...");
        ret = m_delta_setter_client.waitForExistence(ros::Duration(2));

        bool using_left, using_mid, using_right;

        if (!ret)
        {
            ROS_WARN("[SLAMBASE]: Timedout waiting for delta setter");
            using_left = true;
            using_mid = true;
            using_right = true;
        }
        else
        {
            ROS_INFO("[SLAMBASE]: Connected to delta setter");
            nexus_delta_setter::getDeltaActivityRequest rqt;
            nexus_delta_setter::getDeltaActivityResponse resp;
            try
            {
                ret = m_delta_setter_client.call(rqt, resp);
                using_left = resp.delta_left;
                using_mid = resp.delta_mid;
                using_right = resp.delta_right;
            }
            catch (...)
            {
                ROS_FATAL("Exception calling delta setter");
            }
        }

        if (ret)
        {
            if (m_camera_name == "left" && !using_left)
            {
                ROS_WARN("Shutting down left SLAM node");
                ros::shutdown();
            }

            if (m_camera_name == "mid" && !using_mid)
            {
                ROS_WARN("Shutting down mid SLAM node");
                ros::shutdown();
            }

            if (m_camera_name == "right" && !using_right)
            {
                ROS_WARN("Shutting down right SLAM node");
                ros::shutdown();
            }
        }
    }
    
    m_pnh.param<std::string>("camera_frame", m_camera_frame, "mid_overhead_color_optical_frame");

    if (m_image_mode && !m_test_mode)
    {

        it_.reset(new image_transport::ImageTransport(m_nh));
        image_repub_ = it_->advertise("image_repub_topic", 1);
    }

    if (!m_test_mode)
    {
        m_cam_info_sub = m_nh.subscribe("camera_info_topic", 1, &SLAMBASE::cameraInfoCb, this);
        while (!(m_camera_info.has_value()))
        {
            ROS_WARN_THROTTLE(1, "[SLAMBASE::read_params]: Waiting for camera info...");
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            ros::spinOnce();
        }
        ROS_INFO_STREAM("[SLAMBASE::read_params]: Received Camera Info.");
        
        m_camera_info_map[m_camera_frame] = *m_camera_info;
        m_x_top_mul[m_camera_frame] = (0 - m_camera_info->K[2]) / m_camera_info->K[0];
        m_y_top_mul[m_camera_frame] = (0 - m_camera_info->K[5]) / m_camera_info->K[4];
        m_x_mid_mul[m_camera_frame] = (m_camera_info->width / 2 - m_camera_info->K[2]) / m_camera_info->K[0];
        m_y_mid_mul[m_camera_frame] = (m_camera_info->height / 2 - m_camera_info->K[5]) / m_camera_info->K[4];

        m_negative_information_box_visual_pub[m_camera_frame] = m_nh.advertise<visualization_msgs::Marker>("negative_information_box_topic", 1);
        m_kd_box_visual_pub[m_camera_frame] = m_nh.advertise<visualization_msgs::Marker>("kd_box_topic", 1);
    }

    m_pnh.param<bool>("twod_mode", m_twod_mode, false);
    m_pnh.param<bool>("broadcast_transform", m_broadcast_transform, false);
    m_pnh.param<std::string>("reference_frame_id", m_reference_frame, "odom");
    m_pnh.param<std::string>("parent_frame_id", m_parent_frame, "odom");
    m_pnh.param<std::string>("base_frame_id", m_base_frame, "base_footprint");
    m_pnh.param<int>("confidence_count", m_confidence_count, 2);
    m_pnh.param<bool>("use_rviz", m_rviz, false);
    m_pnh.param<bool>("debug_time", p_debug_time, false);
    m_pnh.param<double>("chi2quantile", m_chi2quantile, 0.85);
    m_pnh.param<std::string>("landmark_file_path", m_landmark_file_path, "");
    m_pnh.param<std::string>("properties_file_path", m_properties_file_path, "");
    m_pnh.param<bool>("inflated_visualization", m_inflated_visualization, false);
    m_pnh.param<bool>("debug_association", p_debug_association, false);
    m_pnh.param<bool>("parallel_for", m_parallel_for, true);

    m_pnh.param<bool>("allow_known_association_usage", m_allow_known_association_usage, false);

    m_pnh.param<bool>("time_profiling", m_time_profiling, false);
    m_pnh.param<bool>("time_profiling_per_particle", m_time_profiling_per_particle, false);

    m_pnh.param<std::string>("data_association_method", m_data_association_method, "SCNN");
    assert(m_data_association_method == "SCNN" || m_data_association_method == "JCBB");

    m_pnh.param<bool>("use_kd_tree", m_kd_tree, false);
    m_pnh.param<bool>("negative_information", m_negative_information, false);

    m_pnh.param<double>("landmark_filter_radius", m_landmark_filter_radius, 2.5);

    p_first_measurement = true;
    p_first_iteration = true;

    m_data_association_viz_pub = m_nh.advertise<visualization_msgs::MarkerArray>("viz_data_assoc_topic", 1);
    m_state_viz_pub = m_nh.advertise<visualization_msgs::MarkerArray>("state_viz_topic", 1); // map_visualization

    m_odom_pub = m_nh.advertise<nav_msgs::Odometry>("pf_odom_topic", 1);

    m_map_landmark_pub = m_nh.advertise<nexus_msgs::objectPoints>("landmarks_topic", 1);

    m_association_landmarks_pub = m_nh.advertise<nexus_msgs::objectPoints>("association_landmarks_topic", 1);
    m_outofframe_landmarks_pub = m_nh.advertise<nexus_msgs::objectPoints>("outofframe_landmarks_topic", 1);
    m_landmark_kd_radius_point_pub = m_nh.advertise<visualization_msgs::Marker>("kd_radius_topic", 1);

    m_pnh.param<double>("x_noise", m_x_noise, 1e-3);
    m_pnh.param<double>("y_noise", m_y_noise, 1e-3);
    m_pnh.param<double>("z_noise", m_z_noise, 1e-3);

    double u_v_std_dev;
    double depth_std_dev;

    m_pnh.param<double>("u_v_std_dev", u_v_std_dev, 5);
    m_pnh.param<double>("depth_std_dev", depth_std_dev, 0.002);

    m_measurement_covariance = Eigen::MatrixXd::Zero(3, 3);
    m_measurement_covariance << pow(u_v_std_dev, 2.0), 0, 0,
                                0, pow(u_v_std_dev, 2.0), 0,
                                0, 0, pow(depth_std_dev, 2.0);

    m_Q = Eigen::MatrixXd::Zero(3, 3);
    m_Q << m_x_noise, 0, 0,
            0, m_y_noise, 0,
            0, 0, m_z_noise;

    m_pnh.param<bool>("modulate_variance_from_measurement", m_modulate_variance_from_measurement, false);

    if (m_modulate_variance_from_measurement)
    {
        bool ret = getBaseCameraTransforms();
        if (!ret)
        {
            ROS_ERROR("Failed to get base to camera transforms, unsetting modulate variance flag");
            m_modulate_variance_from_measurement = false;
        }
    }
}

void SLAMBASE::cameraInfoCb(const sensor_msgs::CameraInfo &msg)
{
    m_camera_info = std::make_optional(msg);
    m_cam_info_sub.shutdown();
}

void jacobianBaseCoordinateWithRespectToMeasurement(
    double P0, double P2, double P5, double P6, double Z,
    double a11, double a12, double a13, double a21, double a22, double a23, double a31, double a32, double a33, double u, double v, Eigen::MatrixXd &J)
{
    J = Eigen::MatrixXd::Zero(3, 3);

    double t2;
    double t3;
    double t4;
    double t5;

    //     This function was generated by the Symbolic Math Toolbox version 8.1.
    //     16-Oct-2022 17:24:41
    t2 = 1.0 / P0;
    t3 = 1.0 / P5;
    t4 = P2 - u;
    t5 = P6 - v;
    J(0, 0) = Z * a11 * t2;
    J(1, 0) = Z * a21 * t2;
    J(2, 0) = Z * a31 * t2;
    J(0, 1) = Z * a12 * t3;
    J(1, 1) = Z * a22 * t3;
    J(2, 1) = Z * a32 * t3;
    J(0, 2) = (a13 - a11 * t2 * t4) - a12 * t3 * t5;
    J(1, 2) = (a23 - a21 * t2 * t4) - a22 * t3 * t5;
    J(2, 2) = (a33 - a31 * t2 * t4) - a32 * t3 * t5;
}

void SLAMBASE::updateMeasurementCovariance(nexus_msgs::objectPoint &measurement)
{
    measurement.covariance.clear();
    measurement.covariance.resize(9);

    double z;

    if (std::isnan(measurement.cam[2]))
    {
        throw std::runtime_error("should never have nan value here");
    }

    if (measurement.class_name == 2)
    {
        if (std::isnan(measurement.soil[2]))
        {
            throw std::runtime_error("soil field should never have nan value here");
        }

        if (measurement.soil[2] > measurement.cam[2])
            z = measurement.soil[2];
        else
            z = measurement.cam[2];
    }
    else if (measurement.class_name == 1)
    {
        z = measurement.cam[2];
    }
    else
    {
        throw std::runtime_error("invalid classname");
    }

    Eigen::MatrixXd J;

    jacobianBaseCoordinateWithRespectToMeasurement(
        m_camera_info_map[m_camera_frame].P[0], m_camera_info_map[m_camera_frame].P[2], m_camera_info_map[m_camera_frame].P[5], m_camera_info_map[m_camera_frame].P[6],
        z,
        m_base_to_camera_transform_box[m_camera_frame].getBasis()[0][0], m_base_to_camera_transform_box[m_camera_frame].getBasis()[0][1], m_base_to_camera_transform_box[m_camera_frame].getBasis()[0][2],
        m_base_to_camera_transform_box[m_camera_frame].getBasis()[1][0], m_base_to_camera_transform_box[m_camera_frame].getBasis()[1][1], m_base_to_camera_transform_box[m_camera_frame].getBasis()[1][2],
        m_base_to_camera_transform_box[m_camera_frame].getBasis()[2][0], m_base_to_camera_transform_box[m_camera_frame].getBasis()[2][1], m_base_to_camera_transform_box[m_camera_frame].getBasis()[2][2],
        measurement.u, measurement.v,
        J);

    Eigen::MatrixXd C = J * m_measurement_covariance * J.transpose();

    measurement.covariance[0] = C(0, 0);
    measurement.covariance[1] = C(0, 1);
    measurement.covariance[2] = C(0, 2);

    measurement.covariance[3] = C(1, 0);
    measurement.covariance[4] = C(1, 1);
    measurement.covariance[5] = C(1, 2);

    measurement.covariance[6] = C(2, 0);
    measurement.covariance[7] = C(2, 1);
    measurement.covariance[8] = C(2, 2);
}

void SLAMBASE::updateMeasurementCovariances(nexus_msgs::objectPoints &measurements)
{

    for (auto &i : measurements.boxes)
    {
        updateMeasurementCovariance(i);
    }
}

void SLAMBASE::get_pose_increment(const nav_msgs::Odometry &last, const nav_msgs::Odometry &current, mrpt::poses::CPose3D &poseIncrement)
{

    tf::Quaternion q = tf::Quaternion(
        last.pose.pose.orientation.x,
        last.pose.pose.orientation.y,
        last.pose.pose.orientation.z,
        last.pose.pose.orientation.w);
    tf::Matrix3x3 m = tf::Matrix3x3(q);
    double last_roll, last_pitch, last_yaw;
    m.getRPY(last_roll, last_pitch, last_yaw);

    mrpt::poses::CPose3D last_pose = mrpt::poses::CPose3D(last.pose.pose.position.x, last.pose.pose.position.y, last.pose.pose.position.z, last_yaw, last_pitch, last_roll);

    q = tf::Quaternion(
        current.pose.pose.orientation.x,
        current.pose.pose.orientation.y,
        current.pose.pose.orientation.z,
        current.pose.pose.orientation.w);
    m = tf::Matrix3x3(q);
    double current_roll, current_pitch, current_yaw;
    m.getRPY(current_roll, current_pitch, current_yaw);

    mrpt::poses::CPose3D current_pose = mrpt::poses::CPose3D(current.pose.pose.position.x, current.pose.pose.position.y, current.pose.pose.position.z, current_yaw, current_pitch, current_roll);

    poseIncrement.composeFrom(-last_pose, current_pose);
}

nav_msgs::Odometry TF_to_odom(const tf::StampedTransform &transform)
{
    nav_msgs::Odometry odom_msg;
    odom_msg.header.stamp = transform.stamp_;
    odom_msg.header.frame_id = transform.frame_id_;
    odom_msg.child_frame_id = transform.child_frame_id_;

    odom_msg.pose.pose.position.x = transform.getOrigin().getX();
    odom_msg.pose.pose.position.y = transform.getOrigin().getY();
    odom_msg.pose.pose.position.z = transform.getOrigin().getZ();
    odom_msg.pose.pose.orientation.x = transform.getRotation().x();
    odom_msg.pose.pose.orientation.y = transform.getRotation().y();
    odom_msg.pose.pose.orientation.z = transform.getRotation().z();
    odom_msg.pose.pose.orientation.w = transform.getRotation().w();
    return odom_msg;
}

void fillCovarianceFromOdometry2D(Eigen::MatrixXd &variance, const nav_msgs::Odometry &odom_msg)
{
    variance = Eigen::MatrixXd::Zero(3, 3);
    variance(0, 0) = odom_msg.pose.covariance[0];
    variance(0, 1) = odom_msg.pose.covariance[1];
    variance(0, 2) = odom_msg.pose.covariance[5];

    variance(1, 0) = odom_msg.pose.covariance[6];
    variance(1, 1) = odom_msg.pose.covariance[7];
    variance(1, 2) = odom_msg.pose.covariance[11];

    variance(2, 0) = odom_msg.pose.covariance[30];
    variance(2, 1) = odom_msg.pose.covariance[31];
    variance(2, 2) = odom_msg.pose.covariance[35];
}

void fillCovarianceFromOdometry(Eigen::MatrixXd &variance, const nav_msgs::Odometry &odom_msg)
{
    variance = Eigen::MatrixXd::Zero(6, 6);
    variance(0, 0) = odom_msg.pose.covariance[0];
    variance(0, 1) = odom_msg.pose.covariance[1];
    variance(0, 2) = odom_msg.pose.covariance[2];
    variance(0, 3) = odom_msg.pose.covariance[3];
    variance(0, 4) = odom_msg.pose.covariance[4];
    variance(0, 5) = odom_msg.pose.covariance[5];

    variance(1, 0) = odom_msg.pose.covariance[6];
    variance(1, 1) = odom_msg.pose.covariance[7];
    variance(1, 2) = odom_msg.pose.covariance[8];
    variance(1, 3) = odom_msg.pose.covariance[9];
    variance(1, 4) = odom_msg.pose.covariance[10];
    variance(1, 5) = odom_msg.pose.covariance[11];

    variance(2, 0) = odom_msg.pose.covariance[12];
    variance(2, 1) = odom_msg.pose.covariance[13];
    variance(2, 2) = odom_msg.pose.covariance[14];
    variance(2, 3) = odom_msg.pose.covariance[15];
    variance(2, 4) = odom_msg.pose.covariance[16];
    variance(2, 5) = odom_msg.pose.covariance[17];

    variance(3, 0) = odom_msg.pose.covariance[18];
    variance(3, 1) = odom_msg.pose.covariance[19];
    variance(3, 2) = odom_msg.pose.covariance[20];
    variance(3, 3) = odom_msg.pose.covariance[21];
    variance(3, 4) = odom_msg.pose.covariance[22];
    variance(3, 5) = odom_msg.pose.covariance[23];

    variance(4, 0) = odom_msg.pose.covariance[24];
    variance(4, 1) = odom_msg.pose.covariance[25];
    variance(4, 2) = odom_msg.pose.covariance[26];
    variance(4, 3) = odom_msg.pose.covariance[27];
    variance(4, 4) = odom_msg.pose.covariance[28];
    variance(4, 5) = odom_msg.pose.covariance[29];

    variance(5, 0) = odom_msg.pose.covariance[30];
    variance(5, 1) = odom_msg.pose.covariance[31];
    variance(5, 2) = odom_msg.pose.covariance[32];
    variance(5, 3) = odom_msg.pose.covariance[33];
    variance(5, 4) = odom_msg.pose.covariance[34];
    variance(5, 5) = odom_msg.pose.covariance[35];
}

bool SLAMBASE::look_up_odometry(tf::StampedTransform &transform, const ros::Time &stamp, const std::string &frame_from, const std::string &frame_to, double wait_for)
{
    if (wait_for == 0)
    {
        ROS_WARN("[SLAMBASE]: Must have a waiting time > 0; Will set to 0.1");
        wait_for = 0.1;
    }

    try
    {
        m_listener.waitForTransform(frame_from, frame_to, stamp, ros::Duration(wait_for));
        m_listener.lookupTransform(frame_from, frame_to, stamp, transform);
    }
    catch (tf::TransformException &ex)
    {
        ROS_ERROR("[SLAMBASE]: %s", ex.what());
        std::cerr << "[SLAMBASE]: " << ex.what() << '\n';
        return false;
    }

    return true;
}

bool SLAMBASE::get_query_point(std::unordered_map<std::string, Eigen::MatrixXd> &current_camera_to_world_transform, std::unordered_map<std::string, tf::StampedTransform> &current_world_to_camera_transform, const ros::Time &stamp)
{

    tf::StampedTransform transform;

    bool ret = m_listener.waitForTransform(m_parent_frame, m_camera_frame, stamp, ros::Duration(2));
    if (!ret)
    {
        ROS_ERROR("Failed to find transform from %s to %s", m_parent_frame.c_str(), m_camera_frame.c_str());
        return false;
    }

    m_listener.lookupTransform(m_parent_frame, m_camera_frame,
                               stamp, transform);

    current_world_to_camera_transform[m_camera_frame] = transform;

    Eigen::MatrixXd mat = Eigen::MatrixXd::Zero(4, 4);
    for (int i = 0; i < 3; i++)
    {
        mat.matrix()(i, 3) = transform.inverse().getOrigin()[i];
        for (int j = 0; j < 3; j++)
        {
            mat.matrix()(i, j) = transform.inverse().getBasis()[i][j];
        }
    }

    for (int col = 0; col < 3; col++)
    {
        mat.matrix()(3, col) = 0;
    }
    mat.matrix()(3, 3) = 1;

    current_camera_to_world_transform[m_camera_frame] = mat;

    return true;
}

void remove_duplicate(std::vector<std::pair<size_t, double>> &result_indices_container)
{

    std::sort(std::begin(result_indices_container), std::end(result_indices_container));
    result_indices_container.erase(std::unique(std::begin(result_indices_container), std::end(result_indices_container), [](const std::pair<size_t, double> &a, const std::pair<size_t, double> &b)
                                               { return (a.first == b.first); }),
                                   std::end(result_indices_container));
}

template <typename T, typename F>
void SLAMBASE::landmark_filter_query_kd_tree(std::vector<std::pair<size_t, double>> &result_indices_container, T &landmark_structure, VectorXd &robot_pose)
{
    std::vector<std::pair<size_t, double>> result_container;

    Eigen::MatrixXd transform = Eigen::MatrixXd::Identity(4, 4);
    landmark_structure.setTransform(transform);

    std::shared_ptr<F> index;
    index = std::make_shared<F>(3, landmark_structure, KDTreeSingleIndexAdaptorParams(10));
    index->buildIndex();

    double kd_queryPoint[3];
    kd_queryPoint[0] = robot_pose(0);
    kd_queryPoint[1] = robot_pose(1);
    if (!m_twod_mode)
        kd_queryPoint[2] = robot_pose(2);
    else
        kd_queryPoint[2] = 0;

    //TODO this squaring operation should be offloaded
    RadiusResultSet<double, size_t> resultSet(pow(m_landmark_filter_radius, 2), result_indices_container);
    index->findNeighbors(resultSet, kd_queryPoint, nanoflann::SearchParams(32, 0, false));
}

bool SLAMBASE::populateCameraWorldTransforms(
    std::unordered_map<std::string, Eigen::MatrixXd> &current_camera_to_world_transform,
    std::unordered_map<std::string, tf::StampedTransform> &current_world_to_camera_transform,
    const ros::Time &stamp)
{
    bool ret = get_query_point(current_camera_to_world_transform, current_world_to_camera_transform, stamp);
    if (!ret)
    {
        ROS_ERROR("[SLAMBASE::populateCameraWorldTransforms]: Failed to get query point");
    }
    return ret;
}

// todo only needs to be built once per particle
template <typename T, typename F>
bool SLAMBASE::query_kd_tree(std::vector<std::pair<size_t, double>> &result_indices_container,
                             const std::unordered_map<std::string, Eigen::MatrixXd> &current_camera_to_world_transform,
                             std::map<std::string, std::vector<double>> &box,
                             T &landmark_structure)
{

    std::unordered_map<std::string, Eigen::MatrixXd>::const_iterator d_it = current_camera_to_world_transform.begin();

    while (d_it != current_camera_to_world_transform.end())
    {
        if (p_debug_association)
        {
            std::cout << "current camera to world" << '\n';
            std::cout << d_it->second << '\n';
        }

        landmark_structure.setTransform(d_it->second);

        std::unique_ptr<F> index;
        index = std::make_unique<F>(3, landmark_structure, KDTreeSingleIndexAdaptorParams(10));
        index->buildIndex();
        double kd_queryPoint[3];
        kd_queryPoint[0] = 0;
        kd_queryPoint[1] = 0;
        kd_queryPoint[2] = m_distance_map[d_it->first];

        if (p_debug_association)
        {
            std::cout << "kd_queryPoint" << '\n';
            std::cout << kd_queryPoint[0] << ' ' << kd_queryPoint[1] << ' ' << kd_queryPoint[2] << '\n';
        }

        const double radius = 1;
        std::vector<std::pair<size_t, double>> cam_result_container;
        RadiusResultSet<double, size_t> cam_resultSet(radius, cam_result_container);

        index->findNeighbors(cam_resultSet, kd_queryPoint, nanoflann::SearchParams(32, 0, false, true, box[d_it->first]));
        result_indices_container.insert(
            result_indices_container.end(),
            std::make_move_iterator(cam_result_container.begin()),
            std::make_move_iterator(cam_result_container.end()));

        remove_duplicate(result_indices_container);
        if (p_debug_association)
        {
            std::cout << "kd num results" << '\n';
            std::cout << result_indices_container.size() << '\n';
        }

        ++d_it;
    }

    return true;
}

bool SLAMBASE::broadcast_tf(const mrpt::poses::CPose3D &out_mean)
{

    tf::Transform map_to_base;
    map_to_base.setOrigin(tf::Vector3(out_mean[0], out_mean[1], out_mean[2]));

    mrpt::math::CQuaternionDouble q_;
    out_mean.getAsQuaternion(q_);

    tf::Quaternion q = tf::Quaternion(q_.x(), q_.y(), q_.z(), q_.r());
    q = q.normalize();
    map_to_base.setRotation(q);

    tf::Stamped<tf::Pose> odom_to_map;

    try
    {
        tf::Stamped<tf::Pose> base_to_map(map_to_base.inverse(), m_stampCurrentUpdate, m_base_frame);
        m_listener.transformPose(m_reference_frame, base_to_map, odom_to_map);
    }
    catch (tf::TransformException &e)
    {
        return false;
    }

    tf::Transform latest_odom_to_map = tf::Transform(tf::Quaternion(odom_to_map.getRotation()), tf::Point(odom_to_map.getOrigin()));

    tf::StampedTransform map_to_odom(latest_odom_to_map.inverse(), m_stampCurrentUpdate, m_parent_frame, m_reference_frame);

    m_br.sendTransform(map_to_odom);

    return true;
}

bool SLAMBASE::get_max_depth(const nexus_msgs::objectPoints &observations, double &max_depth)
{

    max_depth = std::numeric_limits<double>::min();

    for (const auto &obj : observations.boxes)
    {
        if ((std::isnan(obj.cam[2])))
        {
            ROS_FATAL("cam[2] field is nan in slam!");
            return false;
        }
        else if (obj.cam[2] < 0)
        {
            ROS_FATAL("cam[2] field is negative in slam!");
            return false;
        }
        else if (obj.cam[2] == 0)
        {
            ROS_FATAL("cam[2] field is zero in slam!");
            return false;
        }
        else
        {
            if (obj.cam[2] > max_depth)
            {
                max_depth = obj.cam[2];
            }
        }
    }

    return true;
}

template bool SLAMBASE::query_kd_tree<Landmarks, my_kd_max_tree_t>(std::vector<std::pair<size_t, double>> &result_indices_container,
                                                                   const std::unordered_map<std::string, Eigen::MatrixXd> &current_camera_to_world_transform,
                                                                   std::map<std::string, std::vector<double>> &box,
                                                                   Landmarks &landmark_structure);

template void SLAMBASE::landmark_filter_query_kd_tree<Landmarks, my_kd_tree_t>(std::vector<std::pair<size_t, double>> &result_indices_container,
                                                                               Landmarks &landmark_structure,
                                                                               VectorXd &robot_pose);
