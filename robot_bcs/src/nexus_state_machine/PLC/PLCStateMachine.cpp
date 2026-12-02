#include "PLCStateMachine.h"
#include <iostream>
#include <map>
#include <string>

PLCStateMachine::PLCStateMachine(std::shared_ptr<ROSInterface> ros_interface, std::shared_ptr<PLCHelper> plc_helper) : m_ros_interface(ros_interface),
                                                                                                                       m_plc_helper(plc_helper),
                                                                                                                       StateMachine(ST_MAX_STATES, States::ST_SHUTDOWN)

{

    ros::NodeHandle &n = m_ros_interface->retrievePublicHandle();
    ros::NodeHandle &nph = m_ros_interface->retrievePrivateHandle();
    m_publish_timer = n.createTimer(ros::Duration(PLCStateMachine::TIMER), &PLCStateMachine::timerCallback, this);

    m_ros_interface->m_software_error_server = std::make_unique<actionlib::SimpleActionServer<nexus_action_service_definition::softwareErrorAction>>(n, "software_error_action", boost::bind(&PLCStateMachine::softwareErrorCb, this, _1), false);

    if (!(m_ros_interface->m_auto_start))
        m_ros_interface->m_virtual_start_server = std::make_optional(n.advertiseService("virtual_start", &PLCStateMachine::virtualStartServiceCb, this));

    m_ros_interface->m_enable_delta_server = n.advertiseService("enable_deltas", &PLCStateMachine::enableDeltasCB, this);

    m_ros_interface->m_clear_error_server = n.advertiseService("clear_error", &PLCStateMachine::clearErrorServiceCb, this);
    m_ros_interface->m_enable_compressor_server = n.advertiseService("enable_compressor", &PLCStateMachine::enableCompressorCb, this);
    m_ros_interface->m_turn_on_lights_server = n.advertiseService("turn_on_lights", &PLCStateMachine::turnOnLightsCb, this);
    m_ros_interface->m_shutdown_robot_server = n.advertiseService("shutdown_robot", &PLCStateMachine::shutdownRobotCb, this);

    m_ros_interface->m_contactor_engage = n.advertiseService("engage_contactor", &PLCStateMachine::engageContactorCb, this);

    m_ros_interface->m_delta_brakes_service = n.advertiseService("delta_brakes", &PLCStateMachine::deltaBrakesCb, this);

    m_ros_interface->m_delta_left_brakes_service = n.advertiseService("left_delta_brake", &PLCStateMachine::deltaLeftBrakesCb, this);
    
    m_ros_interface->m_delta_mid_brakes_service = n.advertiseService("mid_delta_brake", &PLCStateMachine::deltaMidBrakesCb, this);

    m_ros_interface->m_delta_right_brakes_service = n.advertiseService("right_delta_brake", &PLCStateMachine::deltaRightBrakesCb, this);

    ros::Duration d;
    if (m_ros_interface->m_auto_start)
        d = ros::Duration(-1);
    else
        d = ros::Duration(2);

    m_ros_interface->m_kill_action_bcs_client = std::make_unique<actionlib::SimpleActionClient<nexus_action_service_definition::killNodeGroupAction>>("kill_node_group_bcs", true);
    m_ros_interface->m_halt_action_bcs_client = std::make_unique<actionlib::SimpleActionClient<nexus_action_service_definition::haltNodeGroupAction>>("halt_node_group_bcs", true);

    m_ros_interface->m_kill_action_rcs_client = std::make_unique<actionlib::SimpleActionClient<nexus_action_service_definition::killNodeGroupAction>>("kill_node_group_rcs", true);
    m_ros_interface->m_halt_action_rcs_client = std::make_unique<actionlib::SimpleActionClient<nexus_action_service_definition::haltNodeGroupAction>>("halt_node_group_rcs", true);

    m_ros_interface->m_sync_toggle_bcs_client = n.serviceClient<nexus_action_service_definition::toggleSync>("sync_toggle_bcs");
    m_ros_interface->m_sync_toggle_rcs_client = n.serviceClient<nexus_action_service_definition::toggleSync>("sync_toggle_rcs");

    m_ros_interface->initializeROS();

    m_left_gripper_as = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::GripperAction>>(n, "left_gripper_action", boost::bind(&PLCStateMachine::executeDeltaLeftGripperCB, this, _1), false);
    m_mid_gripper_as = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::GripperAction>>(n, "mid_gripper_action", boost::bind(&PLCStateMachine::executeDeltaMidGripperCB, this, _1), false);
    m_right_gripper_as = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::GripperAction>>(n, "right_gripper_action", boost::bind(&PLCStateMachine::executeDeltaRightGripperCB, this, _1), false);

    m_left_blow_as = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::BlowAction>>(n, "left_blow_action", boost::bind(&PLCStateMachine::executeDeltaLeftBlowCB, this, _1), false);
    m_mid_blow_as = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::BlowAction>>(n, "mid_blow_action", boost::bind(&PLCStateMachine::executeDeltaMidBlowCB, this, _1), false);
    m_right_blow_as = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::BlowAction>>(n, "right_blow_action", boost::bind(&PLCStateMachine::executeDeltaRightBlowCB, this, _1), false);

    m_left_gripper_as->start();
    m_mid_gripper_as->start();
    m_right_gripper_as->start();

    m_left_blow_as->start();
    m_mid_blow_as->start();
    m_right_blow_as->start();

    m_ros_interface->m_software_error_server->start();
}

void PLCStateMachine::blow(const nexus_action_service_definition::BlowGoalConstPtr &goal, const GRIPPER_SELECT &gripper)
{

    if (!m_ros_interface->m_enable_air_compressor)
    {
        ROS_ERROR("Compressor not enabled!");

        if (gripper == GRIPPER_SELECT::G_LEFT)
        {
            m_gaction_left_result.success = false;
            m_left_gripper_as->setAborted(m_gaction_left_result);
        }
        else if (gripper == GRIPPER_SELECT::G_MID)
        {
            m_gaction_mid_result.success = false;
            m_mid_gripper_as->setAborted(m_gaction_mid_result);
        }
        else if (gripper == GRIPPER_SELECT::G_RIGHT)
        {
            m_gaction_right_result.success = false;
            m_right_gripper_as->setAborted(m_gaction_right_result);
        }

        return;
    }

    if (goal->blow)
    {

        if (gripper == GRIPPER_SELECT::G_LEFT)
        {
            m_plc_helper->deltaLeftBlowClose();
            if (goal->stop_eventual)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(goal->time * 1000)));
                m_plc_helper->deltaLeftBlowOpen();
            }
        }
        else if (gripper == GRIPPER_SELECT::G_MID)
        {
            m_plc_helper->deltaMidBlowClose();
            if (goal->stop_eventual)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(goal->time * 1000)));
                m_plc_helper->deltaMidBlowOpen();
            }
        }
        else if (gripper == GRIPPER_SELECT::G_RIGHT)
        {
            m_plc_helper->deltaRightBlowClose();
            if (goal->stop_eventual)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(goal->time * 1000)));
                m_plc_helper->deltaRightBlowOpen();
            }
        }
    }
    else
    {

        if (gripper == GRIPPER_SELECT::G_LEFT)
        {
            m_plc_helper->deltaLeftBlowOpen();
        }
        else if (gripper == GRIPPER_SELECT::G_MID)
        {
            m_plc_helper->deltaMidBlowOpen();
        }
        else if (gripper == GRIPPER_SELECT::G_RIGHT)
        {
            m_plc_helper->deltaRightBlowOpen();
        }
    }

    if (gripper == GRIPPER_SELECT::G_LEFT)
    {
        m_gblow_left_result.success = true;
        m_left_blow_as->setSucceeded(m_gblow_left_result);
        return;
    }
    else if (gripper == GRIPPER_SELECT::G_MID)
    {
        m_gblow_mid_result.success = true;
        m_mid_blow_as->setSucceeded(m_gblow_mid_result);
        return;
    }
    else if (gripper == GRIPPER_SELECT::G_RIGHT)
    {
        m_gblow_right_result.success = true;
        m_right_blow_as->setSucceeded(m_gblow_right_result);
        return;
    }
}

void PLCStateMachine::closeOpen(const nexus_action_service_definition::GripperGoalConstPtr &goal, const GRIPPER_SELECT &gripper)
{

    if (!m_ros_interface->m_enable_air_compressor)
    {
        ROS_ERROR("Compressor not enabled!");

        if (gripper == GRIPPER_SELECT::G_LEFT)
        {
            m_gaction_left_result.success = false;
            m_left_gripper_as->setAborted(m_gaction_left_result);
        }
        else if (gripper == GRIPPER_SELECT::G_MID)
        {
            m_gaction_mid_result.success = false;
            m_mid_gripper_as->setAborted(m_gaction_mid_result);
        }
        else if (gripper == GRIPPER_SELECT::G_RIGHT)
        {
            m_gaction_right_result.success = false;
            m_right_gripper_as->setAborted(m_gaction_right_result);
        }

        return;
    }

    if (goal->close)
    {

        if (gripper == GRIPPER_SELECT::G_LEFT)
        {
            m_plc_helper->deltaLeftGripClose();
        }
        else if (gripper == GRIPPER_SELECT::G_MID)
        {
            m_plc_helper->deltaMidGripClose();
        }
        else if (gripper == GRIPPER_SELECT::G_RIGHT)
        {
            m_plc_helper->deltaRightGripClose();
        }
    }
    else
    {

        if (gripper == GRIPPER_SELECT::G_LEFT)
        {
            m_plc_helper->deltaLeftGripOpen();
        }
        else if (gripper == GRIPPER_SELECT::G_MID)
        {
            m_plc_helper->deltaMidGripOpen();
        }
        else if (gripper == GRIPPER_SELECT::G_RIGHT)
        {
            m_plc_helper->deltaRightGripOpen();
        }
    }

    if (gripper == GRIPPER_SELECT::G_LEFT)
    {
        m_gaction_left_result.success = true;
        m_left_gripper_as->setSucceeded(m_gaction_left_result);
        return;
    }
    else if (gripper == GRIPPER_SELECT::G_MID)
    {
        m_gaction_mid_result.success = true;
        m_mid_gripper_as->setSucceeded(m_gaction_mid_result);
        return;
    }
    else if (gripper == GRIPPER_SELECT::G_RIGHT)
    {
        m_gaction_right_result.success = true;
        m_right_gripper_as->setSucceeded(m_gaction_right_result);
        return;
    }
}

void PLCStateMachine::executeDeltaLeftGripperCB(const nexus_action_service_definition::GripperGoalConstPtr &goal)
{
    closeOpen(goal, GRIPPER_SELECT::G_LEFT);
}

void PLCStateMachine::executeDeltaMidGripperCB(const nexus_action_service_definition::GripperGoalConstPtr &goal)
{
    closeOpen(goal, GRIPPER_SELECT::G_MID);
}

void PLCStateMachine::executeDeltaRightGripperCB(const nexus_action_service_definition::GripperGoalConstPtr &goal)
{
    closeOpen(goal, GRIPPER_SELECT::G_RIGHT);
}

void PLCStateMachine::executeDeltaLeftBlowCB(const nexus_action_service_definition::BlowGoalConstPtr &goal)
{
    blow(goal, GRIPPER_SELECT::G_LEFT);
}

void PLCStateMachine::executeDeltaMidBlowCB(const nexus_action_service_definition::BlowGoalConstPtr &goal)
{
    blow(goal, GRIPPER_SELECT::G_MID);
}

void PLCStateMachine::executeDeltaRightBlowCB(const nexus_action_service_definition::BlowGoalConstPtr &goal)
{
    blow(goal, GRIPPER_SELECT::G_RIGHT);
}

void PLCStateMachine::softwareErrorCb(const nexus_action_service_definition::softwareErrorGoalConstPtr &g)
{
    if (!m_plc_software_error_printed)
    {
        std_msgs::String msg;
        msg.data = "ERROR";
        m_ros_interface->m_software_error_publisher.publish(msg);
        ROS_ERROR("[PLCStateMachine]: Received Runtime Software Error:");
        ROS_ERROR("[PLCStateMachine]: Summary: %s", g->error_report.summary_error.data.c_str());
        ROS_ERROR("[PLCStateMachine]: Technical: %s", g->error_report.technical_error.data.c_str());
        ROS_ERROR("[PLCStateMachine]: Recommended Action: %s", g->error_report.recommended_action.data.c_str());
        m_plc_software_error_printed = true;
    }
    
    this->softwareError();

    m_ros_interface->m_software_error_server->setSucceeded(m_ros_interface->m_software_error_result);
    return;
}

bool PLCStateMachine::virtualStartServiceCb(nexus_action_service_definition::virtualStart::Request &req, nexus_action_service_definition::virtualStart::Response &res)
{

    this->powerButtonON();
    return true;
}

bool PLCStateMachine::clearErrorServiceCb(nexus_action_service_definition::clearError::Request &req, nexus_action_service_definition::clearError::Response &res)
{
    m_plc_helper->virtualStart();
    return true;
}

bool PLCStateMachine::shutdownRobotCb(nexus_action_service_definition::shutdownRobot::Request &req, nexus_action_service_definition::shutdownRobot::Response &res)
{
    this->shutDownPressed();
    return true;
}

bool PLCStateMachine::enableDeltasCB(nexus_action_service_definition::enableDeltas::Request &req, nexus_action_service_definition::enableDeltas::Response &res)
{
    m_plc_helper->enableDeltas(req.left, req.mid, req.right);
    return true;
}

bool PLCStateMachine::engageContactorCb(nexus_action_service_definition::contactorEngage::Request &req, nexus_action_service_definition::contactorEngage::Response &res)
{
    m_plc_helper->enablePropulsionMotors(true);
    res.result = true;
    return true;
}

bool PLCStateMachine::turnOnLightsCb(nexus_action_service_definition::turnOnLights::Request &req, nexus_action_service_definition::turnOnLights::Response &res)
{
    if (req.on)
    {
        m_plc_helper->turnLightsOn();
        m_ros_interface->publishLightState(true);
    }
    else
    {
        m_plc_helper->turnLightsOff();
        m_ros_interface->publishLightState(false);
    }
    return true;
}

bool PLCStateMachine::enableCompressorCb(nexus_action_service_definition::enableCompressor::Request &req, nexus_action_service_definition::enableCompressor::Response &res)
{
    m_plc_helper->enableAirCompressor(req.enable);
    m_ros_interface->m_enable_air_compressor = req.enable;
    return true;
}

bool PLCStateMachine::deltaBrakesCb(nexus_action_service_definition::deltaBrakes::Request &rqt, nexus_action_service_definition::deltaBrakes::Response &rsp)
{

    m_plc_helper->engageDeltaBrakes(rqt.engage_left, rqt.engage_mid, rqt.engage_right);
    m_plc_helper->disengageDeltaBrakes(rqt.engage_left, rqt.engage_mid, rqt.engage_right);
    return true;
}

bool PLCStateMachine::deltaLeftBrakesCb(nexus_action_service_definition::deltaBrakes::Request &rqt, nexus_action_service_definition::deltaBrakes::Response &rsp)
{
    if (!(m_ros_interface->m_delta_left_parameter_value))
    {
        ROS_WARN("Not disengaging left delta brake, because it was disabled at parameter level");
        return true;
    }

    bool v = !rqt.engage_left;
    ModbusInterface::instance()->writeRegister(52, v);
    return true;
}

bool PLCStateMachine::deltaMidBrakesCb(nexus_action_service_definition::deltaBrakes::Request &rqt, nexus_action_service_definition::deltaBrakes::Response &rsp)
{
    if (!(m_ros_interface->m_delta_mid_parameter_value))
    {
        ROS_WARN("Not disengaging mid delta brake, because it was disabled at parameter level");
        return true;
    }
    
    bool v = !rqt.engage_mid;
    ModbusInterface::instance()->writeRegister(53, v);
    return true;
}

bool PLCStateMachine::deltaRightBrakesCb(nexus_action_service_definition::deltaBrakes::Request &rqt, nexus_action_service_definition::deltaBrakes::Response &rsp)
{
    if (!(m_ros_interface->m_delta_right_parameter_value))
    {
        ROS_WARN("Not disengaging right delta brake, because it was disabled at parameter level");
        return true;
    }

    bool v = !rqt.engage_right;
    ModbusInterface::instance()->writeRegister(54, v);
    return true;
}

std::ostream &operator<<(std::ostream &os, const PLCStateMachine::States &obj)
{
    static std::map<PLCStateMachine::States, std::string> strings;
    if (strings.size() == 0)
    {
#define INSERT_ELEMENT(p) strings[p] = #p
        INSERT_ELEMENT(PLCStateMachine::States::ST_STANDBY);
        INSERT_ELEMENT(PLCStateMachine::States::ST_STARTUP);
        INSERT_ELEMENT(PLCStateMachine::States::ST_STARTUP_MANUAL);
        INSERT_ELEMENT(PLCStateMachine::States::ST_ENABLED);
        INSERT_ELEMENT(PLCStateMachine::States::ST_ENABLED_MANUAL);
        INSERT_ELEMENT(PLCStateMachine::States::ST_DISABLED);
        INSERT_ELEMENT(PLCStateMachine::States::ST_SHUTDOWN);
        INSERT_ELEMENT(PLCStateMachine::States::ST_RESET_CAN);
        INSERT_ELEMENT(PLCStateMachine::States::ST_INTERMEDIATE);
#undef INSERT_ELEMENT
    }

    return os << strings[obj];
}

void handleHaltNodeGroupAction(std::string group, bool halt, std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::haltNodeGroupAction>> &client)
{
    if (!client->waitForServer(ros::Duration(10)))
    {
        std::string errMsg = "[PLCStateMachine::haltNodeGroup]: Cannot find halt service ";
        errMsg += (group == "AMC") ? "RCS" : "BCS";
        ROS_FATAL(errMsg.c_str());
        return;
    }

    nexus_action_service_definition::haltNodeGroupGoal goal;
    goal.node_group = group;
    goal.halt = halt;
    client->sendGoalAndWait(goal, ros::Duration(30.0), ros::Duration(0.001));

    actionlib::SimpleClientGoalState state = client->getState();
    nexus_action_service_definition::haltNodeGroupResultConstPtr result = client->getResult();

    if (state == actionlib::SimpleClientGoalState::ACTIVE)
    {
        std::string errMsg = "Halt Node Action ";
        errMsg += (group == "AMC") ? "RCS" : "BCS";
        errMsg += " still active, despite timeout";
        throw std::runtime_error(errMsg);
    }

    if (result->result)
    {
        ROS_INFO(state.getText().c_str());
    }
    else
    {
        ROS_WARN(state.getText().c_str());
    }
}

void PLCStateMachine::haltNodeGroup(std::string group, bool halt)
{
    if (group == "AMC")
    {
        handleHaltNodeGroupAction(group, halt, m_ros_interface->m_halt_action_rcs_client);
    }
    else
    {
        handleHaltNodeGroupAction(group, halt, m_ros_interface->m_halt_action_bcs_client);
    }
}

void handleKillNodeGroupAction(std::string group, std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::killNodeGroupAction>> &client)
{
    if (!client->waitForServer(ros::Duration(10)))
    {
        std::string errMsg = "[PLCStateMachine::killNodeGroup]: Cannot find kill service ";
        errMsg += (group == "AMC") ? "RCS" : "BCS";
        ROS_FATAL(errMsg.c_str());
        return;
    }

    nexus_action_service_definition::killNodeGroupGoal goal;
    goal.node_group = group;
    client->sendGoalAndWait(goal, ros::Duration(30.0), ros::Duration(0.001));

    actionlib::SimpleClientGoalState state = client->getState();
    nexus_action_service_definition::killNodeGroupResultConstPtr result = client->getResult();

    if (state == actionlib::SimpleClientGoalState::ACTIVE)
    {
        std::string errMsg = "Kill Node Action ";
        errMsg += (group == "AMC") ? "RCS" : "BCS";
        errMsg += " still active, despite timeout";
        throw std::runtime_error(errMsg);
    }

    if (result->result)
    {
        ROS_INFO(state.getText().c_str());
    }
    else
    {
        ROS_WARN(state.getText().c_str());
    }
}

void PLCStateMachine::killNodeGroup(std::string group)
{
    if (group == "AMC")
    {
        handleKillNodeGroupAction(group, m_ros_interface->m_kill_action_rcs_client);
    }
    else
    {
        handleKillNodeGroupAction(group, m_ros_interface->m_kill_action_bcs_client);
    }
}

bool PLCStateMachine::toggleSync(std::string group, bool v)
{
    nexus_action_service_definition::toggleSync::Request rqt;
    nexus_action_service_definition::toggleSync::Response resp;

    rqt.on = v;

    if (group == "AMC")
    {
        ROS_WARN("Waiting for RCS sync service to become available...");
        m_ros_interface->m_sync_toggle_rcs_client.waitForExistence();
        ROS_INFO("RCS sync service is now available.");

        if (!m_ros_interface->m_sync_toggle_rcs_client.call(rqt, resp))
        {
            ROS_ERROR("Failed to call RCS sync service");
            return false;
        }
    }
    else if (group == "SEVCON")
    {
        ROS_WARN("Waiting for BCS sync service to become available...");
        m_ros_interface->m_sync_toggle_bcs_client.waitForExistence();
        ROS_INFO("BCS sync service is now available.");

        if (!m_ros_interface->m_sync_toggle_bcs_client.call(rqt, resp))
        {
            ROS_ERROR("Failed to call BCS sync service");
            return false;
        }
    }

    return true;
}

void PLCStateMachine::timerCallback(const ros::TimerEvent &event)
{
    std_msgs::String msg;
    msg.data = m_current_state;
    m_ros_interface->state_pub_.publish(msg);
}
