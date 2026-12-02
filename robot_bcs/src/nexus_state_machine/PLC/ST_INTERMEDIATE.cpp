#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, Intermediate, NoEventData)
{
    ROS_INFO_STREAM("State Function " << States::ST_INTERMEDIATE);
    m_plc_helper->writeState(9);

    m_current_state = "INTERMEDIATE";

    ClassError::instance()->display();

    if (m_plc_helper->isManualMode())
    {
        ROS_INFO("Manual Mode");

        if (ClassError::instance()->error_class == 3)
        {
            ROS_ERROR("Class 3 Error in Manual, Transitioning to Disabled.");
            InternalEvent(ST_DISABLED);
        }
        else if (ClassError::instance()->error_class == 2)
        {

            if (m_ros_interface->m_pause_robot_client->isServerConnected())
            {
                nexus_pause_control::PauseGoal goal;
                goal.pause = true;
                m_ros_interface->m_pause_robot_client->sendGoalAndWait(goal);
            }

            char input;
            if (m_ros_interface->m_auto_start)
            {
                ROS_WARN("Class 2 Error in Manual, Auto start will skip prompting user..");
                input = 'y';

                if (!(m_ros_interface->m_virtual_start_server.has_value()))
                {
                    ros::NodeHandle &n = m_ros_interface->retrievePublicHandle();
                    m_ros_interface->m_virtual_start_server = std::make_optional(n.advertiseService("virtual_start", &PLCStateMachine::virtualStartServiceCb, this));
                }
            }
            else
            {
                ROS_WARN("Class 2 Error in Manual, Prompting User..");
                ROS_WARN("Proceed with these errors? Press y");
                std::cin >> input;
            }

            if (input == 'y')
            {
                ROS_INFO("User Accepted Class 2 Error, Returning to Previous State");
                ClassError::instance()->setClass2Mask();
                InternalEvent(GetLastState());                
            }
            else
            {
                m_plc_software_error_printed = true;
                ROS_ERROR("User did not accept errors. Transitioning to Disabled.");
                InternalEvent(ST_DISABLED);
            }
        }
        else if (ClassError::instance()->error_class == 1)
        {
            ROS_INFO_STREAM("Class 1 Error in Manual, Reverting to Previous State " << static_cast<States>(GetLastState()));
            ClassError::instance()->setClass1Mask();
            InternalEvent(GetLastState());
        }
        else
        {
            throw std::logic_error("[Intermediate]: Unknown Class Error");
        }
    }
    else
    {

        ROS_ERROR("Class %d error in Auto Mode, Transitioning to Disabled", (unsigned)ClassError::instance()->error_class);
        InternalEvent(ST_DISABLED);
    }
}
