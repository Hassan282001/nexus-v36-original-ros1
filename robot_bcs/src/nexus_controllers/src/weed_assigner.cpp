#include <weed_assigner.h>
#include <thread>
#include <chrono>

WeedAssigner::WeedAssigner(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{

    if (!readParams())
        return;

    ROS_INFO("[WeedAssigner::WeedAssigner]: read params!");

    if (m_modulate_velocity)
    {
        m_velocity_robot_client = std::make_shared<actionlib::SimpleActionClient<nexus_velocity_manager::VelocityAction>>("velocity_robot_interface", true);
        m_velocity_robot_client->waitForServer();
    }
    
    m_vertical_pad_handler = std::make_unique<VerticalPadConfig>(m_pnh);

    ROS_INFO_STREAM("[WeedAssigner::WeedAssigner]: Vertical Pad for " << m_delta_frame_name.c_str() << ' ' 
                   << m_vertical_pad_handler->getVerticalPadX() << ' ' 
                   << m_vertical_pad_handler->getVerticalPadY() << ' ' 
                   << m_vertical_pad_handler->getVerticalPadZ());

    /*
    Create corresponding area checkers
    */

    m_codian_manager.registerCodian(m_delta_frame_name);

    /*
    Publishers (Output of node)
    */
    m_delta_weed_pub = m_nh.advertise<nexus_msgs::objectPoints>("delta_weed_landmarks", 1);
    m_delta_crop_pub = m_nh.advertise<nexus_msgs::objectPoints>("delta_crop_landmarks", 1);

    m_left_exclusion_publisher = m_nh.advertise<std_msgs::Float64>("left_exclusion", 1, true);
    m_right_exclusion_publisher = m_nh.advertise<std_msgs::Float64>("right_exclusion", 1, true);
    m_left_exclusion_enable_publisher = m_nh.advertise<std_msgs::Bool>("left_exclusion_enable", 1, true);
    m_right_exclusion_enable_publisher = m_nh.advertise<std_msgs::Bool>("right_exclusion_enable", 1, true);
    this->objectExclusionLeft(m_left_exclusion_offset);
    this->objectExclusionRight(m_right_exclusion_offset);
    this->objectExclusionLeftEnable(m_left_exclusion_enabled);
    this->objectExclusionRightEnable(m_right_exclusion_enabled);


    m_odom_sub = m_nh.subscribe("odom_topic", 1, &WeedAssigner::odomCb, this);

    /*
    Subscribe to the weed and crop topics
    */

    /*Subscribe to delta end effector pose topic*/

    if (m_weed_slam && !m_crop_slam)
    {
        m_weed_only_sub = m_nh.subscribe("landmark_weed_topic", 1, &WeedAssigner::callback_wo, this);
    }
    else if (m_crop_slam && !m_weed_slam)
    {
        m_crop_only_sub = m_nh.subscribe("landmark_crop_topic", 1, &WeedAssigner::callback_co, this);
    }
    else
    {
        m_weed_sub.subscribe(m_nh, "landmark_weed_topic", 1);
        m_crop_sub.subscribe(m_nh, "landmark_crop_topic", 1);

        m_exact_synchronizer = new message_filters::Synchronizer<m_exact_policy>(m_exact_policy(5), m_weed_sub, m_crop_sub);
        m_exact_synchronizer->registerCallback(boost::bind(&WeedAssigner::callback, this, _1, _2));
    }
}

bool WeedAssigner::readParams()
{
    /*
        Decide which deltas we are using
    */

    m_weed_slam = m_pnh.param("weed_slam", false);
    m_crop_slam = m_pnh.param("crop_slam", false);

    m_modulate_velocity = m_pnh.param("modulate_velocity", false);

    double r;
    r = m_pnh.param("modulate_velocity_threshold", 0.8);
    m_modulate_velocity_threshold_sq = pow(r, 2);

    if (m_pnh.hasParam("delta_frame_name"))
    {
        m_pnh.getParam("delta_frame_name", m_delta_frame_name);
    }
    else
    {
        ROS_ERROR("[WeedAssigner::readParams]: please provide delta_frame_name parameter");
        return false;
    }

    m_pnh.param<std::string>("parent_frame", m_parent_frame, "map");

    /*Make sure we are actually given the frame name*/
    if (!m_pnh.hasParam("delta_gripper_frame"))
    {
        ROS_ERROR("[WeedAssigner::readParams]: please provide delta_gripper_frame parameter");
        return false;
    }

    m_pnh.getParam("delta_gripper_frame", m_delta_gripper_frame_name);

    /*Make sure we are actually given the frame name*/
    if (!m_pnh.hasParam("delta_ee_name"))
    {
        ROS_ERROR("[WeedAssigner::readParams]: please provide delta_ee_name parameter");
        return false;
    }

    m_pnh.getParam("delta_ee_name", m_delta_end_effector_frame_name);

    tf::StampedTransform transform;
    try
    {
        m_listener.waitForTransform(m_delta_end_effector_frame_name, m_delta_gripper_frame_name, ros::Time(0), ros::Duration(30));
        m_listener.lookupTransform(m_delta_end_effector_frame_name, m_delta_gripper_frame_name, ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
        ROS_ERROR("%s", ex.what());
        return false;
    }

    m_initial_offset_x = m_pnh.param<double>("gripper_offset_x", 0.0);    
    m_initial_offset_y = m_pnh.param<double>("gripper_offset_y", 0.0);

    m_gripper_offset_x = transform.getOrigin().getX();
    m_gripper_offset_y = transform.getOrigin().getY();
    m_gripper_offset_z = transform.getOrigin().getZ();

    m_gripper_offset_x_initial = m_gripper_offset_x;
    m_gripper_offset_y_initial = m_gripper_offset_y;
    
    gripperOffsetX(m_initial_offset_x);
    gripperOffsetY(m_initial_offset_y);

    m_left_exclusion_offset = m_pnh.param<double>("left_object_exclusion_offset", 0);
    m_right_exclusion_offset = m_pnh.param<double>("right_object_exclusion_offset", 0);
    m_right_exclusion_enabled = m_pnh.param<bool>("right_object_exclusion_enable", true);
    m_left_exclusion_enabled = m_pnh.param<bool>("left_object_exclusion_enable", true);    
    
    m_ddr.reset(new ddynamic_reconfigure::DDynamicReconfigure(m_pnh));
    setupDdreconfigureParams();

    return true;
}

void WeedAssigner::setupDdreconfigureParams()
{
    double init = 0;
    m_ddr->registerVariable<double>("gripper_offset_x", m_initial_offset_x, boost::bind(&WeedAssigner::gripperOffsetX, this, _1), "gripper_offset_x", -0.04, 0.04);
    m_ddr->registerVariable<double>("gripper_offset_y", m_initial_offset_y, boost::bind(&WeedAssigner::gripperOffsetY, this, _1), "gripper_offset_y", -0.04, 0.04);

    float exclusion_range = m_delta_frame_name == "mid_delta_base_frame" ? 0.8 : 0.75;
    m_ddr->registerVariable<double>("left_object_exclusion_offset", m_left_exclusion_offset, boost::bind(&WeedAssigner::objectExclusionLeft, this, _1), "left_object_exclusion_offset", 0, exclusion_range);
    m_ddr->registerVariable<double>("right_object_exclusion_offset", m_right_exclusion_offset, boost::bind(&WeedAssigner::objectExclusionRight, this, _1), "right_object_exclusion_offset", 0, exclusion_range);
    
    m_ddr->registerVariable<bool>("left_object_exclusion_enable", m_left_exclusion_enabled, boost::bind(&WeedAssigner::objectExclusionLeftEnable, this, _1), "left_object_exclusion_enable");
    m_ddr->registerVariable<bool>("right_object_exclusion_enable", m_right_exclusion_enabled, boost::bind(&WeedAssigner::objectExclusionRightEnable, this, _1), "right_object_exclusion_enable");

	m_ddr->publishServicesTopics();
}

void WeedAssigner::gripperOffsetX(double v)
{

    if (m_delta_frame_name == "mid_delta_base_frame")
    {
        m_gripper_offset_x = m_gripper_offset_x_initial + v;    
    }
    else if (m_delta_frame_name == "left_delta_base_frame")
    {
        m_gripper_offset_y = m_gripper_offset_y_initial + v;
    }
    else if (m_delta_frame_name == "right_delta_base_frame")
    {
        m_gripper_offset_y = m_gripper_offset_y_initial - v;
    }

}

void WeedAssigner::gripperOffsetY(double v)
{
    if (m_delta_frame_name == "mid_delta_base_frame")
    {
        m_gripper_offset_y = m_gripper_offset_y_initial + v;
    }
    else if (m_delta_frame_name == "left_delta_base_frame")
    {
        m_gripper_offset_x = m_gripper_offset_x_initial - v;
    }
    else if (m_delta_frame_name == "right_delta_base_frame")
    {
        m_gripper_offset_x = m_gripper_offset_x_initial + v;
    }

}

void WeedAssigner::objectExclusionLeft(double offset) {
    m_left_exclusion = m_codian_manager.getLeftSideVector().getY() - offset;

    std_msgs::Float64 msg;
    msg.data = m_left_exclusion;
    m_left_exclusion_publisher.publish(msg);
}

void WeedAssigner::objectExclusionRight(double offset) {
    m_right_exclusion = m_codian_manager.getRightSideVector().getY() + offset;

    std_msgs::Float64 msg;
    msg.data = m_right_exclusion;
    m_right_exclusion_publisher.publish(msg);
}

void WeedAssigner::objectExclusionLeftEnable(bool v) {
    m_left_exclusion_enabled = v;

    std_msgs::Bool msg;
    msg.data = v;
    m_left_exclusion_enable_publisher.publish(msg);
}

void WeedAssigner::objectExclusionRightEnable(bool v) {
    m_right_exclusion_enabled = v;

    std_msgs::Bool msg;
    msg.data = v;
    m_right_exclusion_enable_publisher.publish(msg);
}

bool WeedAssigner::objectInReducedWorkArea(nexus_msgs::objectPoint object) {
    double y = object.base[1];
    bool in_left = y < m_left_exclusion || !m_left_exclusion_enabled;
    bool in_right = y > m_right_exclusion || !m_right_exclusion_enabled;

    return in_left && in_right;
}

WeedAssigner::~WeedAssigner()
{
}

void WeedAssigner::process(const nexus_msgs::objectPoints::ConstPtr &weed_msg, const nexus_msgs::objectPoints::ConstPtr &crop_msg)
{
    m_stampCurrentUpdate = weed_msg->header.stamp;

    nexus_msgs::objectPoints cropMessage;
    cropMessage.header = crop_msg->header;

    nexus_msgs::objectPoints weedMessage;
    weedMessage.header = weed_msg->header;

    m_weed_landmarks.clear();
    for (const auto &i : weed_msg->boxes)
    {
        if (!this->objectInReducedWorkArea(i)) continue;
        m_weed_landmarks.push_back(i);
    }

    m_crop_landmarks.clear();
    for (const auto &i : crop_msg->boxes)
    {
        if (!this->objectInReducedWorkArea(i)) continue;
        m_crop_landmarks.push_back(i);
    }

    /*Determine which weeds CAN be assigned to which deltas*/
    bool slow_down = false;
    std::vector<bool> weed_assignments;
    setAssignments(m_weed_landmarks, weed_assignments, slow_down, "weeds");

    std::vector<bool> crop_assignments;
    setAssignments(m_crop_landmarks, crop_assignments, slow_down, "crops");

    if (m_modulate_velocity)
    {
        if (!(m_velocity_robot_client->isServerConnected()))
        {
            ROS_ERROR("[WeedAssigner::process]: Velocity Client Not Connected!");
        }
        else
        {
            if (m_slow_down_state != slow_down)
            {
                nexus_velocity_manager::VelocityGoal goal;
                goal.deccelerate = slow_down;
                m_velocity_robot_client->sendGoal(goal);
                m_slow_down_state = slow_down;
            }
        }
    }

    ROS_DEBUG_STREAM("[WeedAssigner::process]: Input Size " << m_weed_landmarks.size());

    int i = 0;
    std::vector<nexus_msgs::objectPoint>::iterator it = m_weed_landmarks.begin();
    while (it != m_weed_landmarks.end())
    {
        bool erased = false;
        if (!weed_assignments[i])
        {
            it = m_weed_landmarks.erase(it);
        }
        else
        {
            ++it;	
        }

        i++;
    }
    weedMessage.boxes = m_weed_landmarks;

    i = 0;
    it = m_crop_landmarks.begin();
    while (it != m_crop_landmarks.end())
    {
        bool erased = false;
        if (!crop_assignments[i])
        {
            it = m_crop_landmarks.erase(it);
        }
        else
        {
            ++it;	
        }

        i++;
    }
    cropMessage.boxes = m_crop_landmarks;

    m_delta_weed_pub.publish(weedMessage);
    m_delta_crop_pub.publish(cropMessage);

}

void WeedAssigner::callback_wo(const nexus_msgs::objectPoints::ConstPtr &weed_msg)
{
    nexus_msgs::objectPoints::Ptr crop_msg = boost::make_shared<nexus_msgs::objectPoints>();
    crop_msg->header = weed_msg->header;
    process(weed_msg, crop_msg);
}

void WeedAssigner::callback_co(const nexus_msgs::objectPoints::ConstPtr &crop_msg)
{
    nexus_msgs::objectPoints::Ptr weed_msg = boost::make_shared<nexus_msgs::objectPoints>();
    weed_msg->header = crop_msg->header;
    process(weed_msg, crop_msg);
}

void WeedAssigner::callback(const nexus_msgs::objectPoints::ConstPtr &weed_msg, const nexus_msgs::objectPoints::ConstPtr &crop_msg)
{
    process(weed_msg, crop_msg);
}

bool WeedAssigner::transformDeltaToBase(const double &xb, const double &yb, const double &zb, double &x, double &y, double &z) const
{
    geometry_msgs::PointStamped in, out;

    in.header.stamp = m_stampCurrentUpdate;
    in.point.x = xb;
    in.point.y = yb;
    in.point.z = zb;

    in.header.frame_id = m_delta_frame_name;

    try
    {
        m_listener.transformPoint("base_footprint", in, out);
    }
    catch (tf::TransformException)
    {
        ROS_ERROR("[WeedAssigner::transformDeltaToBase]: Failed to transform landmark from (base_footprint) to (%s)", in.header.frame_id.c_str());
        return false;
    }

    x = out.point.x;
    y = out.point.y;
    z = out.point.z;
    return true;
}

bool WeedAssigner::transformBaseToDelta(const double &xb, const double &yb, const double &zb, double &x, double &y, double &z) const
{
    geometry_msgs::PointStamped in, out;
    in.header.frame_id = "base_footprint";
    in.header.stamp = m_stampCurrentUpdate;
    in.point.x = xb;
    in.point.y = yb;
    in.point.z = zb;

    try
    {
        m_listener.transformPoint(m_delta_frame_name, in, out);
    }
    catch (tf::TransformException)
    {
        ROS_ERROR("[WeedAssigner::transformBaseToDelta]: Failed to transform landmark from (base_footprint) to (%s)", m_delta_frame_name.c_str());
        return false;
    }

    x = out.point.x;
    y = out.point.y;
    z = out.point.z;
    return true;
}

bool WeedAssigner::getRequiredDeltaMotion(const double &xb, const double &yb, const double &zb, double &x, double &y, double &z) const
{

    if (!transformBaseToDelta(xb, yb, zb, x, y, z))
        return false;

    x -= m_gripper_offset_x;
    y -= m_gripper_offset_y;
    z -= m_gripper_offset_z;

    x += m_vertical_pad_handler->getVerticalPadX();
    y += m_vertical_pad_handler->getVerticalPadY();
    z += m_vertical_pad_handler->getVerticalPadZ();
    
    return true;
}

void WeedAssigner::odomCb(const nav_msgs::OdometryConstPtr &msg)
{
    m_odom = std::make_optional(*msg);
}

void WeedAssigner::setAssignments(std::vector<nexus_msgs::objectPoint> &boxes, std::vector<bool>& wa_assignments, bool &slow_down, const std::string& prefix)
{
    /*wa->working area*/
    wa_assignments.assign(boxes.size(), false);

    /*Initialize weed counts*/

    int num_weeds_wa = 0;

    int num_depth_excessive = 0;
    int num_depth_insufficient = 0;

    double average_deviation_bottom = 0;
    double average_deviation_top = 0;

    Eigen::VectorXd lin_vel = Eigen::Vector3d::Zero(3);
    Eigen::VectorXd ang_vel = Eigen::Vector3d::Zero(3);

    double now;
    double dt;

    if (m_odom.has_value())
    {
        lin_vel(0) = m_odom->twist.twist.linear.x;
        now = ros::Time::now().toSec();
        dt = (now - m_stampCurrentUpdate.toSec()); 
        
    }

    for (int i = 0; i < boxes.size(); i++)
    {
        boxes[i].delta.clear();
        boxes[i].delta.resize(3);

        if (!getRequiredDeltaMotion(boxes[i].base[0], boxes[i].base[1], boxes[i].base[2], boxes[i].delta[0], boxes[i].delta[1], boxes[i].delta[2]))
        {
            ROS_ERROR("[WeedAssigner::setAssignments]: Failed to get required delta motion");
            continue;
        }

        bool in_wa = m_codian_manager.isInWorkingArea(boxes[i].delta[0], boxes[i].delta[1], boxes[i].delta[2], 0.0);
        
        bool in_wa_after_projection = false;
        
        if (m_odom.has_value() && !in_wa)
        {
            Eigen::VectorXd landmark_location(4);
            landmark_location << boxes[i].base[0], boxes[i].base[1], boxes[i].base[2], 1;

            Eigen::VectorXd predicted = getPredictedLocation(landmark_location, lin_vel, ang_vel, dt);
            
            geometry_msgs::PointStamped d_point;
            transformStaticPoint(predicted(0), predicted(1), predicted(2), "base_footprint", m_delta_frame_name, d_point, m_listener);

            d_point.point.x -= m_gripper_offset_x;
            d_point.point.y -= m_gripper_offset_y;
            d_point.point.z -= m_gripper_offset_z;

            d_point.point.x += m_vertical_pad_handler->getVerticalPadX();
            d_point.point.y += m_vertical_pad_handler->getVerticalPadY();
            d_point.point.z += m_vertical_pad_handler->getVerticalPadZ();
            
            in_wa_after_projection = m_codian_manager.isInWorkingArea(d_point.point.x, d_point.point.y, d_point.point.z, 0.0);
    
            in_wa |= in_wa_after_projection;
        }
        
        
        bool infront = m_codian_manager.isInFront(boxes[i].base[0], boxes[i].base[1], boxes[i].base[2]);
        bool infront_exclusive = m_codian_manager.isInFrontExclusive(boxes[i].base[0], boxes[i].base[1], boxes[i].base[2], boxes[i].delta[0], boxes[i].delta[1]);
        bool isbehind_exclusive = m_codian_manager.isBehindExclusive(boxes[i].base[0], boxes[i].base[1], boxes[i].base[2], boxes[i].delta[0], boxes[i].delta[1]);

        if (in_wa)
        {
            num_weeds_wa++;
            wa_assignments[i] = true;
        }

        if (m_modulate_velocity)
        {
            double r = pow(boxes[i].delta[0], 2) + pow(boxes[i].delta[1], 2);
            if (in_wa || (infront && (r < m_modulate_velocity_threshold_sq)))
            {
                slow_down = true;
            }
        }

        if (!infront_exclusive && !isbehind_exclusive && !in_wa)
        {

            if (boxes[i].delta[2] < codian_td4_kinematics::zBottom)
            {
                num_depth_excessive++;
                average_deviation_bottom += fabs(boxes[i].delta[2] - codian_td4_kinematics::zBottom);
            }
            else if (boxes[i].delta[2] < codian_td4_kinematics::zConeTop)
            {
                num_depth_excessive++;
                average_deviation_bottom += fabs(boxes[i].delta[2] - codian_td4_kinematics::zConeTop);
            }

            if (boxes[i].delta[2] > codian_td4_kinematics::zTop)
            {
                num_depth_insufficient++;
                average_deviation_top += fabs(boxes[i].delta[2] - codian_td4_kinematics::zTop);
            }
        }

    }

    int total_above_blow_in = num_depth_excessive + num_depth_insufficient + num_weeds_wa;
    if (num_depth_excessive > 0)
    {
        ROS_WARN("[WeedAssigner::setAssignments][%s]: %d out of %d %s too deep by an average of %f", m_delta_frame_name.c_str(), num_depth_excessive, total_above_blow_in, prefix.c_str(), average_deviation_bottom / num_depth_excessive);
    }

    if (num_depth_insufficient > 0)
    {
        ROS_WARN("[WeedAssigner::setAssignments][%s]: %d out of %d %s too shallow by an average of %f", m_delta_frame_name.c_str(), num_depth_insufficient, total_above_blow_in, prefix.c_str(), average_deviation_top / num_depth_insufficient);
    }

    return;
}
