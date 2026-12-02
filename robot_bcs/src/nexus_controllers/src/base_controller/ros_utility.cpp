
#include "controller.h"
#include "sys/stat.h"

void Controller::transformStaticPoint(const double &x, const double &y, const double &z, const std::string &from, const std::string &to, geometry_msgs::PointStamped &point_out) const
{

    geometry_msgs::PointStamped point_in;
    point_in.header.frame_id = from;
    point_in.header.stamp = ros::Time(0);
    point_in.point.x = x;
    point_in.point.y = y;
    point_in.point.z = z;
    m_listener.transformPoint(to, point_in, point_out);
}

bool Controller::readParams()
{
    double rest_position_x;
    m_pnh.param<double>("rest_position_x", rest_position_x, 0);

    double rest_position_y;
    m_pnh.param<double>("rest_position_y", rest_position_y, 0);

    double rest_position_z;
    m_pnh.param<double>("rest_position_z", rest_position_z, -0.58);

    m_rest_position = Vec3(rest_position_x, rest_position_y, rest_position_z);

    m_pnh.param<bool>("thinning", m_thinning, false);

    m_pnh.param<bool>("sample_random", m_sample_random, false);
    m_pnh.param<bool>("weeding_paused", m_weeding_paused, true);
    m_pnh.param<bool>("use_gripper", m_use_gripper, false);
    m_pnh.param<bool>("debug", m_debug, false);
    m_pnh.param<bool>("dry_run", m_dry_run, false);

    m_pnh.param<bool>("use_average_velocity_projection", m_use_average_velocity_projection, true);
    m_pnh.param<bool>("use_velocity_buffer", m_use_velocity_buffer, true);

    std::string velocity_project_setting;
    m_pnh.param<std::string>("velocity_project_setting", velocity_project_setting, "v_except_z");

    if (velocity_project_setting == "v_except_z")
        m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_EXCEPT_Z;
    else if (velocity_project_setting == "v_full")
        m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_FULL;
    else if (velocity_project_setting == "v_x_yaw")
        m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_X_YAW;
    else if (velocity_project_setting == "v_x_y_yaw")
        m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_X_Y_YAW;
    else if (velocity_project_setting == "v_x")
        m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_X;
    else
        m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_X_Y_YAW;

    m_pnh.param<bool>("pick_on_loop", m_pick_on_loop, false);

    m_pnh.param<double>("gripper_length", m_gripper_length, 0.0762);
    m_pnh.param<bool>("drop_along", m_drop_along, false);
    m_pnh.param<bool>("ignore_twist_state", m_ignore_twist_state, false);

    if (m_drop_along)
    {
        if (m_ignore_twist_state)
        {
            m_resolution = 15;
        }
        else
        {
            m_resolution = 11;
            m_twist_resolution = 4;
        }

    }
    else
    {
        if (m_ignore_twist_state)
        {
            m_resolution = 12;    
        }
        else
        {
            m_resolution = 8;
            m_twist_resolution = 4;
        }   

        m_go_up_resolution = 4;
      
    }

    m_pnh.param<double>("time_blow_offset", m_time_blow_offset, 0.1);

    m_pnh.param<double>("time_gripper_offset", m_time_gripper_offset, 0.0);

    m_pnh.param<double>("time_open_offset", m_time_open_gripper_offset, 0.1);
    
    m_pnh.param<bool>("publish_statistics", m_publish_statistics, true);

    m_pnh.param<double>("gripper_pad", m_gripper_pad, 0.75);

    m_pnh.param<double>("projection_time", m_projection_time, 0.2);

    double m_acc;
    m_pnh.param<double>("max_acceleration", m_acc, 25);
    m_max_acceleration.resize(3);
    m_max_acceleration[0] = m_acc;
    m_max_acceleration[1] = m_acc;
    m_max_acceleration[2] = m_acc;

    m_pnh.param<double>("rest_max_acceleration", m_acc, 25);
    m_rest_max_acceleration.resize(3);
    m_rest_max_acceleration[0] = m_acc;
    m_rest_max_acceleration[1] = m_acc;
    m_rest_max_acceleration[2] = m_acc;

    double m_vel;
    m_pnh.param<double>("max_velocity", m_vel, 5);

    m_max_velocity.resize(3);
    m_max_velocity[0] = m_vel;
    m_max_velocity[1] = m_vel;
    m_max_velocity[2] = m_vel;

    m_pnh.param<bool>("project_time", m_project_time, false);

    m_pnh.param<bool>("user_input", m_user_input, false);
    m_pnh.param<bool>("user_pass_idle", m_user_pass_idle, true);

    m_pnh.param<double>("go_up_height_z", m_go_up_height_z, 0.075);
    if (m_go_up_height_z < 0)
    {
        ROS_FATAL("max parabolic offset should never be less than 0");
        return false;
    }

    m_pnh.param<double>("wait_time_thread_pad", m_wait_time_thread_pad, 0.0);
    m_pnh.param<bool>("collision_avoidance", m_collision_avoidance, true);

    m_pnh.param<double>("blow_time", m_blow_time, 0.35);
    m_pnh.param<bool>("use_blow", m_use_blow, false);

    m_pnh.param<bool>("gripper_optimize_rotation", m_gripper_optimize_rotation, false);

    m_pnh.param<bool>("publish_termination_time", m_publish_termination_time, false);

    /*Make sure we are actually given the frame name*/
    if (!m_pnh.hasParam("delta_frame_name"))
    {
        ROS_ERROR("please provide delta_frame_name parameter");
        return false;
    }

    m_pnh.getParam("delta_frame_name", m_delta_frame_name);

    /*Make sure the transform for that frame is availabble*/
    if (!m_listener.waitForTransform("base_footprint", m_delta_frame_name,
                                     ros::Time(0), ros::Duration(30)))
    {
        ROS_ERROR("Failed to find transform between base_footprint and %s", m_delta_frame_name.c_str());
        return false;
    }
    else
    {
        ROS_INFO("[Controller]: Got transform from base_footprint to %s", m_delta_frame_name.c_str());
    }

    /*Make sure we are actually given the frame name*/
    if (!m_pnh.hasParam("delta_gripper_frame"))
    {
        ROS_ERROR("please provide delta_gripper_frame parameter");
        return false;
    }

    m_pnh.getParam("delta_gripper_frame", m_delta_gripper_frame_name);

    /*Make sure we are actually given the frame name*/
    if (!m_pnh.hasParam("delta_ee_name"))
    {
        ROS_ERROR("please provide delta_ee_name parameter");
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

    m_gripper_offset_x = transform.getOrigin().getX();
    m_gripper_offset_y = transform.getOrigin().getY();
    m_gripper_offset_z = transform.getOrigin().getZ();

    ROS_INFO("Gripper Offset %f %f %f", m_gripper_offset_x, m_gripper_offset_y, m_gripper_offset_z);

    m_pnh.param<bool>("really_send", m_really_send, true);

    m_pnh.param<double>("max_gripper_acceleration", m_max_gripper_acceleration, 100);
    /*Are we doing gripper optimization?*/
    m_gripper_optimization = m_pnh.param("gripper_optimization", false);

    m_gripper_optimizer = GripperOptimization(m_pnh, m_pnh);

    m_pnh.param<bool>("visualize_target", m_visualize_target, false);
    m_pnh.param<bool>("exhaustive_debug", m_exhaustive_debug, false);
    m_pnh.param<bool>("time_debug", m_time_debug, false);

    m_service_pauseWeeding = m_nh.advertiseService("pause_weeding", &Controller::pauseWeedingCB, this);
    m_weeding_state_subscriber = m_nh.subscribe("weeding_state", 1, &Controller::weedingStateCB, this);
    m_purge_ppc = m_nh.advertiseService("reset_previous_point_checker", &Controller::purgePPCCB, this);

    if (m_duration_from_file)
    {

        tf::StampedTransform transform;
        try
        {
            m_listener.waitForTransform("base_footprint", m_delta_frame_name,
                                        ros::Time(0), ros::Duration(3));
            m_listener.lookupTransform("base_footprint", m_delta_frame_name,
                                       ros::Time(0), transform);
        }
        catch (tf::TransformException ex)
        {
            ROS_ERROR("[CodianManager]: %s", ex.what());
        }

        m_rotation_only.setOrigin(tf::Vector3(0, 0, 0));
        m_rotation_only.setBasis(transform.inverse().getBasis());
    }

    if (m_duration_from_file)
    {
        tf::Vector3 b_point;
        b_point.setX(-1);
        b_point.setY(0);
        b_point.setZ(0);
        m_delta_zero_twist_vector = m_rotation_only * b_point;  

    }
    p_ddr.reset(new ddynamic_reconfigure::DDynamicReconfigure(m_pnh));
    setupDdreconfigureParams();
    return true;
}

void Controller::weedingStateCB(const std_msgs::Bool& msg)
{
    m_weeding_paused = !msg.data;
    m_weeding_state_subscriber.shutdown();
}

bool Controller::pauseWeedingCB(nexus_action_service_definition::pause::Request &rqt, nexus_action_service_definition::pause::Response &resp)
{
    m_weeding_paused = rqt.pause;
    return true;
}

bool Controller::purgePPCCB(nexus_action_service_definition::purge::Request &rqt, nexus_action_service_definition::purge::Response &resp)
{
    {
        std::lock_guard<std::mutex> scoped_lock(m_prune_mutex);

        m_weed_attempted_previous_point_checker.clearPostedLandmarks();
        m_weed_abandoned_previous_point_checker.clearPostedLandmarks();
        m_weed_collision_point_checker.clearPostedLandmarks();

        m_crop_attempted_previous_point_checker.clearPostedLandmarks();
        m_crop_abandoned_previous_point_checker.clearPostedLandmarks();
        m_crop_collision_point_checker.clearPostedLandmarks();    
    }

    {
        std::lock_guard<std::mutex> scoped_lock(m_overhead_measurement_lock);
        m_overhead_weed_measurements.boxes.clear();
        m_overhead_crop_measurements.boxes.clear();
    }

    return true;
}

void Controller::setupDdreconfigureParams()
{
    p_ddr->registerVariable<bool>("use_gripper", m_use_gripper, boost::bind(&Controller::use_gripper_cb, this, _1), "use_gripper");

    p_ddr->registerVariable<bool>("use_blow", m_use_blow, boost::bind(&Controller::useBlowCB, this, _1), "use_blow");
    p_ddr->registerVariable<double>("go_up_height_z", m_go_up_height_z, boost::bind(&Controller::go_up_height_z_CB, this, _1), "go_up_height_z", 0.02, 0.30);

    p_ddr->registerVariable<double>("projection_time", m_projection_time, boost::bind(&Controller::projectionTimeCB, this, _1), "projection_time", 0.01, 0.2);
    p_ddr->registerVariable<double>("time_gripper_offset", m_time_gripper_offset, boost::bind(&Controller::timeGripperOffsetCB, this, _1), "time_gripper_offset", 0.05, 0.2);
    p_ddr->registerVariable<double>("time_open_gripper_offset", m_time_open_gripper_offset, boost::bind(&Controller::timeOpenGripperOffsetCB, this, _1), "time_open_gripper_offset", 0.001, 0.4);
    
    p_ddr->publishServicesTopics();
}
