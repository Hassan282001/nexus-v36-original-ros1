#include "controller.h"

Controller::Controller(ros::NodeHandle &nh, ros::NodeHandle &pnh, CONTROLLER_TYPES type) : m_nh(nh), m_pnh(pnh), m_type(type), m_target_prioritization()
{
    m_pnh.getParam("robot_name", m_robot_name);
    m_pnh.param<bool>("sim_mode", m_sim_mode, false);
    m_pnh.param<bool>("predict_trajectory_times", m_predict_trajectory_times, false);
    
    assert(m_robot_name == "mid" || m_robot_name == "left" || m_robot_name == "right");
    
    m_pnh.param<bool>("duration_from_file", m_duration_from_file, false);
    if (m_duration_from_file)
    {
        m_grid_search = std::make_shared<GridSearch>(m_pnh);
        ROS_INFO("[Controller]: %s: Read Values from File!", m_delta_frame_name.c_str());
    }    
    
    if (!m_sim_mode)
    {
        m_delta_setter_client = m_nh.serviceClient<nexus_delta_setter::getDeltaActivity>("get_delta_activity");
        bool ret;

        ROS_WARN("[Controller]: waiting for get_delta_activity service indefinitely...");
        ret = m_delta_setter_client.waitForExistence();

        m_shutdown = false;
        bool using_left, using_mid, using_right;

        if (!ret)
        {
            ROS_FATAL("[Controller]: Timedout waiting for delta setter");
        }
        else
        {
            ROS_INFO("[Controller]: Connected to delta setter");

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
            if (m_robot_name == "left" && !using_left)
            {
                ROS_WARN("Shutting down left Ctrl node");
                m_shutdown = true;
            }

            if (m_robot_name == "mid" && !using_mid)
            {
                ROS_WARN("Shutting down mid Ctrl node");
                m_shutdown = true;
            }

            if (m_robot_name == "right" && !using_right)
            {
                ROS_WARN("Shutting down right Ctrl node");
                m_shutdown = true;
            }
        }

        if (m_shutdown)
            return;
            
    }
    

    if (!readParams())
    {
        ROS_FATAL("[Controller]: Failed to Read Params");
    }

    if (m_publish_statistics)
    {
        m_abandoned_weed_publisher = m_nh.advertise<std_msgs::UInt32>("delta_weed_abandoned", 1);
        m_commanded_weed_publisher = m_nh.advertise<std_msgs::UInt32>("delta_weed_commanded", 1);
        m_attempted_weed_publisher = m_nh.advertise<std_msgs::UInt32>("delta_weed_attempted", 1);
        m_collision_error_weed_publisher = m_nh.advertise<std_msgs::UInt32>("collision_weed_error", 1);
        m_general_error_weed_publisher = m_nh.advertise<std_msgs::UInt32>("delta_weed_error", 1);

        m_abandoned_crop_publisher = m_nh.advertise<std_msgs::UInt32>("delta_crop_abandoned", 1);
        m_commanded_crop_publisher = m_nh.advertise<std_msgs::UInt32>("delta_crop_commanded", 1);
        m_attempted_crop_publisher = m_nh.advertise<std_msgs::UInt32>("delta_crop_attempted", 1);
        m_collision_error_crop_publisher = m_nh.advertise<std_msgs::UInt32>("collision_crop_error", 1);
        m_general_error_crop_publisher = m_nh.advertise<std_msgs::UInt32>("delta_crop_error", 1);
    }

    /*Subscribe to delta end effector pose topic*/
    m_delta_sub = m_nh.subscribe("delta_topic", 1, &Controller::deltaCb, this);
    
    if (m_visualize_target)
    {
        m_target_viz_pub = m_nh.advertise<visualization_msgs::MarkerArray>("viz_one_step_target", 1);
    }

    m_trajectory_active = false;

    ROS_INFO("[Controller]: %s: Connecting to Trajectory Action Server...", m_delta_frame_name.c_str());
    /*Client for trajectory interface , this is the interface that moves the delta*/
    m_trajectory_client = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>>("trajectory_action", true);
    m_trajectory_client->waitForServer();
    ROS_INFO("[Controller]: %s: Connected to Trajectory Action Server", m_delta_frame_name.c_str());

    ROS_INFO("[Controller]: %s: Connecting to Gripper Action Server...", m_delta_frame_name.c_str());
    m_gripper_client = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::GripperAction>>("gripper_action", true);
    m_gripper_client->waitForServer();
    ROS_INFO("[Controller]: %s: Connected to Gripper Action Server", m_delta_frame_name.c_str());

    ROS_INFO("[Controller]: %s: Connecting to Blow Action Server...", m_delta_frame_name.c_str());
    m_blow_client = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::BlowAction>>("blow_action", true);
    m_blow_client->waitForServer();
    ROS_INFO("[Controller]: %s: Connected to Blow Action Server", m_delta_frame_name.c_str());

    m_velocity_buffer = std::make_shared<VelocityBuffer>(m_nh, m_pnh);

    /*Susbcribe to output of EKF*/
    m_odom_sub = m_nh.subscribe("odom_topic", 1, &Controller::odomCb, this);

    m_state_publisher = m_nh.advertise<std_msgs::String>("state_topic", 1);
    m_error_text_publisher = m_nh.advertise<std_msgs::String>("controller_error_topic", 1, true);

    m_codian_manager.registerCodian(m_delta_frame_name);

    m_time_projector = std::make_shared<TimeProjector>();

    m_pause_robot_client = std::make_shared<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>>("pause_robot_interface", true);
    m_pause_robot_client->waitForServer(ros::Duration(2));

    m_pick_time = m_nh.advertise<std_msgs::Float64>("pick_time_topic", 1, true);

    if (m_type == CONTROLLER_TYPES::C_ONESTEP)
    {
        /*Subscribe to my data (crop/weed/pose)*/
        m_overhead_weed_sub.subscribe(m_nh, "overhead_landmark_pose_weed_topic", 1);
        m_overhead_crop_sub.subscribe(m_nh, "overhead_landmark_pose_crop_topic", 1);

        /*Use exact syncrhnoizer as messages have identical time stamp*/
        m_overhead_exact_synchronizer = new message_filters::Synchronizer<m_exact_policy>(m_exact_policy(10), m_overhead_weed_sub, m_overhead_crop_sub);
        m_overhead_exact_synchronizer->registerCallback(boost::bind(&Controller::overhead_measCB, this, _1, _2));
    }

    m_user_pass_idle_input = m_nh.advertiseService("user_pass_idle_input", &Controller::userPassIdleCb, this);

    m_target_prioritization.add<DistanceFromBackFunction>(1.0);
    m_target_prioritization.add<GripperDistance2DFunction>(1.1);

    ROS_INFO("[Controller]: %s: Initialized", m_delta_frame_name.c_str());
}

bool Controller::userPassIdleCb(nexus_controllers::userPassIdle::Request &rqt, nexus_controllers::userPassIdle::Request &resp)
{
    m_user_pass_idle = rqt.pass;
    return true;
}

void Controller::publishState()
{
    std_msgs::String data;
    data.data = fullStateToString(m_state);
    m_state_publisher.publish(data);
}

Controller::~Controller()
{
    if (m_type == CONTROLLER_TYPES::C_ONESTEP && !m_shutdown)
        delete m_overhead_exact_synchronizer;
}
