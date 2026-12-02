#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, Startup, NoEventData)
{

    ROS_INFO_STREAM("State Function " << States::ST_STARTUP);
    if (m_ros_interface->m_pause_robot_client->isServerConnected())
    {
        nexus_pause_control::PauseGoal goal;
        goal.pause = false;
        m_ros_interface->m_pause_robot_client->sendGoalAndWait(goal);
    }
    m_current_state = "STARTUP";

    m_plc_helper->enableAirCompressor(m_ros_interface->m_enable_air_compressor);
    m_plc_helper->enablePropulsionLogic(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));
    toggleSync("SEVCON", true);

    m_plc_helper->enableHeight(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    m_plc_helper->enableSteering(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));

    if (m_ros_interface->m_turn_on_lights){
        m_plc_helper->turnLightsOn();
        m_ros_interface->publishLightState(true);
    }else{
        m_plc_helper->turnLightsOff();
        m_ros_interface->publishLightState(false);
    }

    if (m_ros_interface->m_using_amc){
    m_plc_helper->engageDeltaBrakes(true, true, true);
    m_plc_helper->enableDeltas(m_ros_interface->m_delta_left_active && m_ros_interface->m_delta_left_parameter_value, 
                                m_ros_interface->m_delta_mid_active && m_ros_interface->m_delta_mid_parameter_value, 
                                m_ros_interface->m_delta_right_active && m_ros_interface->m_delta_right_parameter_value
                                );
    }else{
        m_plc_helper->engageDeltaBrakes(false, false, false);
        m_plc_helper->enableDeltas(false, false, false);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2500));

    std::map<uint8_t, std::vector<std::string>> error_registers = m_plc_helper->getErrorRegisters();
    if (ClassError::instance()->populateClassError(error_registers))
    {
        InternalEvent(ST_INTERMEDIATE);
    }
    else
    {
        InternalEvent(ST_RESET_CAN);
    }
}

ENTRY_DEFINE(PLCStateMachine, EntryStartup, NoEventData)
{

    ROS_INFO_STREAM("Entering State " << States::ST_STARTUP);
    m_plc_helper->writeState(3);
}
