#include "ros_interface.h"

ROSInterface::ROSInterface(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{

    m_nh.param<bool>("/using_amc", m_using_amc, true);
    m_nh.param<bool>("/using_steering_linak", m_using_steering_linak, true);
    m_nh.param<bool>("/using_sevcon", m_using_sevcon, true);
    m_nh.param<bool>("/using_height_linak", m_using_height_linak, true);

    m_nh.param<bool>("/delta_left_active", m_delta_left_parameter_value, false);
    m_nh.param<bool>("/delta_mid_active", m_delta_mid_parameter_value, false);
    m_nh.param<bool>("/delta_right_active", m_delta_right_parameter_value, false);

    m_pnh.param<bool>("enable_air_compressor", m_enable_air_compressor, true);
    m_pnh.param<double>("battery_threshold", m_voltage_threshold, 47);
    m_pnh.param<bool>("ignore_battery_level", m_ignore_battery_level, false);

    m_pnh.param<bool>("enable_pause_client", m_enable_pause_client, true);
    m_pnh.param<bool>("turn_on_lights", m_turn_on_lights, false);

    m_pnh.param<bool>("enable_amc", m_enable_amc, true);
    m_pnh.param<bool>("bringup_trajectory_controllers", m_bringup_trajectory_controllers, true);
    
    m_pnh.param<bool>("disengage_delta_brakes", m_disengage_delta_brakes, true);

    m_pnh.param<bool>("initialize_can", m_initialize_can, true);
    m_pnh.param<bool>("read_and_filter", m_read_and_filter, true);
    m_auto_start = m_pnh.param<bool>("auto_start", false);

    m_delta_setter_client = m_nh.serviceClient<nexus_delta_setter::setDeltaActivity>("set_delta_activity");
}

ROSInterface::~ROSInterface() {}

void ROSInterface::initializeROS()
{

    state_pub_ = m_nh.advertise<std_msgs::String>("plc_state", 1, true);
    lights_pub_ = m_nh.advertise<std_msgs::Bool>("lights", 1, true);

    m_home_client = std::make_unique<actionlib::SimpleActionClient<nexus_action_service_definition::HomeAction>>("home_deltas", true);

    m_motor_group_control_bcs_client_ = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::controlMotorGroupAction>>("initialize_motor_group_bcs", true);
    m_motor_group_control_rcs_client_ = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::controlMotorGroupAction>>("initialize_motor_group_rcs", true);

    m_amc_read_and_filter_client_ = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::AMCReadAndFilterAction>>("read_and_filter_amc", true);

    m_publish_battery_voltage = m_nh.advertise<std_msgs::Float64>("battery_voltage", 1);

    m_pause_robot_client = std::make_unique<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>>("pause_robot_interface_plc", true);

    m_read_plc_register_service = m_nh.advertiseService("read_plc_register", &ROSInterface::readPLCRegisterCB, this);
    m_write_plc_register_service = m_nh.advertiseService("write_plc_register", &ROSInterface::writePLCRegisterCB, this);

    m_enable_slow_can_devices_service = m_nh.advertiseService("enable_slow_can_devices", &ROSInterface::enableSlowCANDevicesCB, this);

    m_e_stop_service = m_nh.advertiseService("e_stop", &ROSInterface::eStopService, this);

    m_software_error_publisher = m_nh.advertise<std_msgs::String>("software_error_message", 1);

    m_current_67_pub = m_nh.advertise<std_msgs::UInt16>("current_67", 1);
    m_current_69_pub = m_nh.advertise<std_msgs::UInt16>("current_69", 1);
    m_current_71_pub = m_nh.advertise<std_msgs::UInt16>("current_71", 1);
    m_current_73_pub = m_nh.advertise<std_msgs::UInt16>("current_73", 1);

    front_lidar_pub = m_nh.advertise<std_msgs::Bool>("lidar/front", 1);
    rear_lidar_pub = m_nh.advertise<std_msgs::Bool>("lidar/rear", 1);
}

bool ROSInterface::readPLCRegisterCB(nexus_action_service_definition::readPLCRegister::Request &rqt, nexus_action_service_definition::readPLCRegister::Response &rsp)
{
    uint16_t v;
    ModbusInterface::instance()->readRegister(rqt.reg, 1, &v);
    rsp.value = v;
    return true;
}

bool ROSInterface::writePLCRegisterCB(nexus_action_service_definition::writePLCRegister::Request &rqt, nexus_action_service_definition::writePLCRegister::Response &rsp)
{
    uint16_t v = static_cast<uint16_t>(rqt.value);
    ModbusInterface::instance()->writeRegister(rqt.reg, v);
    return true;
}

bool ROSInterface::enableSlowCANDevicesCB(nexus_action_service_definition::enableSlowCANDevices::Request &rqt, nexus_action_service_definition::enableSlowCANDevices::Response &rsp)
{
    uint16_t v = static_cast<uint16_t>(rqt.value);
    ModbusInterface::instance()->writeRegister(61, v);
    ModbusInterface::instance()->writeRegister(65, v);
    ModbusInterface::instance()->writeRegister(64, v);
    return true;
}

bool ROSInterface::eStopService(std_srvs::SetBool::Request &rqt, std_srvs::SetBool::Response &rsp)
{
    ROS_WARN("E Stop with %d", rqt.data);
    ModbusInterface::instance()->writeRegister(44, rqt.data);
    return true;
}

void ROSInterface::publishBatteryVoltage(const double &val)
{
    std_msgs::Float64 v;
    v.data = val;
    m_publish_battery_voltage.publish(v);
}

void ROSInterface::publishCurrents(uint16_t current67, uint16_t current69, uint16_t current71, uint16_t current73)
{
    std_msgs::UInt16 v;
    v.data = current67;
    m_current_67_pub.publish(v);
    v.data = current69;
    m_current_69_pub.publish(v);
    v.data = current71;
    m_current_71_pub.publish(v);
    v.data = current73;
    m_current_73_pub.publish(v);
}

void ROSInterface::publishFrontLidar(bool frontLidar)
{
    std_msgs::Bool objectDetectedByFrontLidar;
    objectDetectedByFrontLidar.data = frontLidar;
    front_lidar_pub.publish(objectDetectedByFrontLidar);
}

void ROSInterface::publishRearLidar(bool rearLidar)
{
    std_msgs::Bool objectDetectedByRearLidar;
    objectDetectedByRearLidar.data = rearLidar;
    rear_lidar_pub.publish(objectDetectedByRearLidar);
}

void ROSInterface::publishLightState(bool light_state)
{
    std_msgs::Bool msg;
    msg.data = light_state;
    lights_pub_.publish(msg);
}

bool ROSInterface::executeAction(const std::string &group, const std::string &action, const std::string &client_type, const std::string &error_msg)
{
    auto client = (client_type == "rcs") ? m_motor_group_control_rcs_client_ : m_motor_group_control_bcs_client_;

    if (!client->waitForServer(ros::Duration(10)))
    {
        ROS_FATAL_STREAM("[" << error_msg << "]: Cannot call " << group << " server, because action server is not connected. Please check that the " << client_type << " process is running.");
        return false;
    }

    nexus_action_service_definition::controlMotorGroupGoal goal;
    goal.group = group;
    goal.action = action;

    client->sendGoal(goal);

    bool finished_before_timeout = client->waitForResult(ros::Duration(30.0));

    if (finished_before_timeout)
    {
        actionlib::SimpleClientGoalState state = client->getState();
        nexus_action_service_definition::controlMotorGroupResultConstPtr result = client->getResult();

        if (result->result)
        {
            ROS_INFO_STREAM(group << " " << action << " finished: " << state.toString());
            return true;
        }
        else
        {
            ROS_ERROR_STREAM(group << " " << action << ' ' << state.getText().c_str());
            ROS_ERROR("[PLCStateMachine]: Received Initialization Software Error:");
            ROS_ERROR("[PLCStateMachine]: Summary: %s", result->error_report.summary_error.data.c_str());
            ROS_ERROR("[PLCStateMachine]: Technical: %s", result->error_report.technical_error.data.c_str());
            ROS_ERROR("[PLCStateMachine]: Recommended Action: %s", result->error_report.recommended_action.data.c_str());
            
            return false;
        }
    }
    else
    {
        ROS_ERROR_STREAM(group << " " << action << ": Action did not finish before the time out.");
        return false;
    }
}

bool ROSInterface::initializeAllAMC()
{
    return executeAction("AMC", "initialize", "rcs", "ROSInterface::initializeAllAMC");
}

bool ROSInterface::initializeAllSEVCON()
{
    return executeAction("SEVCON", "initialize", "bcs", "ROSInterface::initializeAllSEVCON");
}

bool ROSInterface::initializeHeightLINAK()
{
    return executeAction("LINAK_HEIGHT", "initialize", "bcs", "ROSInterface::initializeHeightLINAK");
}

bool ROSInterface::initializeSteeringLINAK()
{
    return executeAction("LINAK_STEERING", "initialize", "bcs", "ROSInterface::initializeSteeringLINAK");
}

bool ROSInterface::initializeBrakeService()
{
    return executeAction("AMC", "brake", "rcs", "ROSInterface::initializeBrakeService");
}

bool ROSInterface::amcStart()
{
    return executeAction("AMC", "start", "rcs", "ROSInterface::amcStart");
}

bool ROSInterface::sevconStart()
{
    return executeAction("SEVCON", "start", "bcs", "ROSInterface::sevconStart");
}

bool ROSInterface::amcEnable()
{
    return executeAction("AMC", "enable", "rcs", "ROSInterface::amcEnable");
}

bool ROSInterface::sevconEnable()
{
    return executeAction("SEVCON", "enable", "bcs", "ROSInterface::sevconEnable");
}

bool ROSInterface::sevconBringUpControllers()
{
    return executeAction("SEVCON", "trajectory", "bcs", "ROSInterface::sevconBringUpControllers");
}

bool ROSInterface::amcBringUpControllers()
{
    return executeAction("AMC", "trajectory", "rcs", "ROSInterface::amcBringUpControllers");
}

bool ROSInterface::steeringLINAKBringUpControllers()
{
    return executeAction("LINAK_STEERING", "trajectory", "bcs", "ROSInterface::steeringLINAKBringUpControllers");
}

bool ROSInterface::heightLINAKBringUpControllers()
{
    return executeAction("LINAK_HEIGHT", "trajectory", "bcs", "ROSInterface::heightLINAKBringUpControllers");
}

bool ROSInterface::disableAMC()
{
    return executeAction("AMC", "disable", "rcs", "ROSInterface::disableAMC");
}

bool ROSInterface::disableSEVCON()
{
    return executeAction("SEVCON", "disable", "bcs", "ROSInterface::disableSEVCON");
}

bool ROSInterface::disableHEIGHTLINAK()
{
    return executeAction("LINAK_HEIGHT", "disable", "bcs", "ROSInterface::disableHEIGHTLINAK");
}

bool ROSInterface::disableSTEERINGLINAK()
{
    return executeAction("LINAK_STEERING", "disable", "bcs", "ROSInterface::disableHEIGHTLINAK");
}

bool ROSInterface::homeDeltas()
{

    // Wait for the server for 5 seconds
    if (!m_home_client->waitForServer(ros::Duration(5.0))) {
        ROS_WARN("Home Action server did not become available within 5 seconds.");
        return false;
    }

    // Send the goal to the server
    nexus_action_service_definition::HomeGoal goal;  // Empty goal as per definition
    m_home_client->sendGoal(goal);

    // Wait for 15 seconds for a result
    if (!m_home_client->waitForResult(ros::Duration(15.0))) {
        ROS_WARN("Home Action server: No result received in 15 seconds. Preempting.");
        m_home_client->cancelGoal();
        return false;
    }

    ROS_INFO_STREAM("AMC Homing finished: Succeeded");
    return true;
}

bool ROSInterface::readAndFilter()
{
    if (!m_amc_read_and_filter_client_->waitForServer(ros::Duration(10)))
    {
        ROS_FATAL("[ROSInterface::ReadAndFilter]: Cannot call read_and_filter AMCs server, because action servcer is not connected. Please check that the RCS process is running.");
        return false;
    }

    nexus_action_service_definition::AMCReadAndFilterGoal goal;
    m_amc_read_and_filter_client_->sendGoal(goal);

    bool finished_before_timeout = m_amc_read_and_filter_client_->waitForResult(ros::Duration(120.0));

    if (finished_before_timeout)
    {
        actionlib::SimpleClientGoalState state = m_amc_read_and_filter_client_->getState();
        ROS_INFO("[ROSInterface::ReadAndFilter] Action finished: %s", state.toString().c_str());

        nexus_action_service_definition::AMCReadAndFilterResultConstPtr result = m_amc_read_and_filter_client_->getResult();

        if (result->result == 1)
        {

            m_delta_left_active = result->delta_left;
            m_delta_mid_active = result->delta_mid;
            m_delta_right_active = result->delta_right;
            return true;
        }
        else
        {
            ROS_ERROR(state.getText().c_str());
            return false;
        }
    }
    else
    {
        ROS_ERROR("[ROSInterface::ReadAndFilter]: Action did not finish before the time out.");
        return false;
    }

    return true;
}

ros::NodeHandle &ROSInterface::retrievePublicHandle()
{
    return m_nh;
}

ros::NodeHandle &ROSInterface::retrievePrivateHandle()
{
    return m_pnh;
}
