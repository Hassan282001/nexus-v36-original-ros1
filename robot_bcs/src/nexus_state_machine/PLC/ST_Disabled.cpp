#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, Disabled, NoEventData)
{
    ROS_INFO_STREAM("State Function " << States::ST_DISABLED);
    std_msgs::String msg;
    msg.data = "DISABLED";
    m_ros_interface->state_pub_.publish(msg);

    m_plc_helper->writeState(1);

    m_plc_helper->enableDeltas(false, false, false);
    m_plc_helper->engageDeltaBrakes(true, true, true);    

    haltNodeGroup("LINAK_STEERING", true);
    m_ros_interface->disableSTEERINGLINAK();
    killNodeGroup("LINAK_STEERING");

    haltNodeGroup("LINAK_HEIGHT", true);
    m_ros_interface->disableHEIGHTLINAK();
    killNodeGroup("LINAK_HEIGHT");
    
    haltNodeGroup("SEVCON", true);
    m_ros_interface->disableSEVCON();
    killNodeGroup("SEVCON");

    toggleSync("SEVCON", false);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    m_plc_helper->enableHeight(false);
    m_plc_helper->enableSteering(false);
    m_plc_helper->enablePropulsionMotors(false);    
    m_plc_helper->enableAirCompressor(false);
    m_plc_helper->turnLightsOff();
    m_ros_interface->publishLightState(false);
}

//m_plc_helper->virtualStart();
EXIT_DEFINE(PLCStateMachine, ExitDisabled)
{
    m_plc_helper->virtualStart();
}