#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, Shutdown, NoEventData)
{

    ROS_INFO_STREAM("State Function " << States::ST_SHUTDOWN);

    std_msgs::String msg;
    msg.data = "SHUTDOWN";
    m_ros_interface->state_pub_.publish(msg);
    m_current_state = "SHUTDOWN";

    if (m_ros_interface->m_using_sevcon)
    {
        haltNodeGroup("SEVCON", true);
        m_ros_interface->disableSEVCON();
        killNodeGroup("SEVCON");
    }

    if (m_ros_interface->m_using_steering_linak)
    {
        haltNodeGroup("LINAK_STEERING", true);
        m_ros_interface->disableSTEERINGLINAK();
        killNodeGroup("LINAK_STEERING");
    }

    if (m_ros_interface->m_using_height_linak)
    {
        haltNodeGroup("LINAK_HEIGHT", true);
        m_ros_interface->disableHEIGHTLINAK();
        killNodeGroup("LINAK_HEIGHT");
    }

    if (m_ros_interface->m_using_amc)
    {
        if (!m_ros_interface->homeDeltas())
        {
            ROS_ERROR("Failed to Home on shutdown, proceeding anyways..");
        }
        
        haltNodeGroup("AMC", true);
        m_ros_interface->disableAMC();
    }

    m_plc_helper->engageDeltaBrakes(true, true, true);

    if (m_ros_interface->m_using_amc)
    {
        killNodeGroup("AMC");
    }

    m_plc_helper->enableDeltas(false, false, false);
    m_plc_helper->enableHeight(false);
    m_plc_helper->enablePropulsionMotors(false);
    toggleSync("SEVCON", false);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    m_plc_helper->enablePropulsionLogic(false);
    m_plc_helper->enableSteering(false);
    m_plc_helper->enableAirCompressor(false);
}
