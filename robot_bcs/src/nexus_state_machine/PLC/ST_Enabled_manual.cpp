#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, EnabledManual, NoEventData)
{
    ROS_INFO_STREAM("State Function " << States::ST_ENABLED_MANUAL);
    m_plc_helper->writeState(8);
    
    m_current_state = "ENABLED_MANUAL";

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
