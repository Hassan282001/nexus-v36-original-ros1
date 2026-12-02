#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, Enabled, NoEventData)
{
    ROS_INFO_STREAM("State Function " << States::ST_ENABLED);

    m_plc_helper->writeState(5);

    m_current_state = "ENABLED";

    std_msgs::String msg;
    msg.data = "No_Error";
    m_ros_interface->m_software_error_publisher.publish(msg);

    if (m_ros_interface->m_pause_robot_client->isServerConnected())
    {
        nexus_pause_control::PauseGoal goal;
        goal.pause = false;
        m_ros_interface->m_pause_robot_client->sendGoalAndWait(goal);
    }
}

EXIT_DEFINE(PLCStateMachine, ExitEnabled)
{

    ROS_INFO_STREAM("Exiting State " << States::ST_ENABLED);
}