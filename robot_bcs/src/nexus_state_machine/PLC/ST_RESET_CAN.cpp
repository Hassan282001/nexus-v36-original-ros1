#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, ResetCan, NoEventData)
{

    ROS_INFO_STREAM("State Function " << States::ST_RESET_CAN);

    if (m_ros_interface->m_pause_robot_client->isServerConnected())
    {
        nexus_pause_control::PauseGoal goal;
        goal.pause = false;
        m_ros_interface->m_pause_robot_client->sendGoalAndWait(goal);
    }

    m_current_state = "RESET_CAN";

    if (m_ros_interface->m_using_sevcon)
    {
        if (!m_ros_interface->initializeAllSEVCON())
        {
            InternalEvent(ST_DISABLED);
            return;
        }

        if (!m_ros_interface->sevconStart())
        {
            InternalEvent(ST_DISABLED);
            return;
        }

        if (!m_ros_interface->sevconEnable())
        {
            InternalEvent(ST_DISABLED);
            return;
        }

        if (!m_ros_interface->sevconBringUpControllers())
        {
            InternalEvent(ST_DISABLED);
            return;
        }
    }

    if (m_ros_interface->m_using_steering_linak)
    {
        if (!m_ros_interface->initializeSteeringLINAK())
        {
            InternalEvent(ST_DISABLED);
            return;
        }

        if (!m_ros_interface->steeringLINAKBringUpControllers())
        {
            InternalEvent(ST_DISABLED);
            return;
        }
    }

    if (m_ros_interface->m_using_height_linak)
    {
        if (!m_ros_interface->initializeHeightLINAK())
        {
            InternalEvent(ST_DISABLED);
            return;
        }

        if (!m_ros_interface->heightLINAKBringUpControllers())
        {
            InternalEvent(ST_DISABLED);
            return;
        }
    }

    if (m_ros_interface->m_using_amc)
    {

        if (m_ros_interface->m_enable_amc)
        {
            if (!m_ros_interface->amcEnable())
            {
                InternalEvent(ST_DISABLED);
                return;
            }
        }

        if (m_ros_interface->m_bringup_trajectory_controllers)
        {
            if (!m_ros_interface->amcBringUpControllers())
            {
                InternalEvent(ST_DISABLED);
                return;
            }
        }
            
        if (m_ros_interface->m_enable_amc && m_ros_interface->m_bringup_trajectory_controllers)
        {
            if (!m_ros_interface->homeDeltas())
            {
                ROS_ERROR("Failed to Home on startup, proceeding anyways..");
            }
        }
    }

    if (m_plc_helper->isManualMode())
        InternalEvent(ST_ENABLED_MANUAL);
    else
        InternalEvent(ST_ENABLED);
}
