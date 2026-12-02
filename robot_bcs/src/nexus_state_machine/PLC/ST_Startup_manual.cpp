#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, StartupManual, NoEventData)
{

    ROS_INFO_STREAM("State Function " << States::ST_STARTUP_MANUAL);

    if (m_ros_interface->m_pause_robot_client->isServerConnected())
    {
        nexus_pause_control::PauseGoal goal;
        goal.pause = false;
        m_ros_interface->m_pause_robot_client->sendGoalAndWait(goal);
    }

    m_current_state = "STARTUP_MANUAL";

    if (m_ros_interface->m_enable_air_compressor)
        m_plc_helper->enableAirCompressor(true);

    if (m_ros_interface->m_using_sevcon)
    {

        m_plc_helper->enablePropulsionLogic(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(3000));
        toggleSync("SEVCON", true);
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(500)); // revert

    if (m_ros_interface->m_using_steering_linak)
    {
        m_plc_helper->enablePropulsionLogic(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        m_plc_helper->enableHeight(true);
        m_plc_helper->enableSteering(true);

        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    }

    if (m_ros_interface->m_using_height_linak)
    {
        m_plc_helper->enablePropulsionLogic(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        m_plc_helper->enableHeight(true);
        m_plc_helper->enableSteering(true);

        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    }

    if (m_ros_interface->m_turn_on_lights){
        m_plc_helper->turnLightsOn();
        m_ros_interface->publishLightState(true);
    }
    else{
        m_ros_interface->publishLightState(false);
    }

    if (m_ros_interface->m_using_amc)
    {
        m_plc_helper->engageDeltaBrakes(true, true, true);
        if (m_ros_interface->m_enable_amc || m_ros_interface->m_bringup_trajectory_controllers)
            m_plc_helper->enableDeltas(m_ros_interface->m_delta_left_active && m_ros_interface->m_delta_left_parameter_value, 
                                       m_ros_interface->m_delta_mid_active && m_ros_interface->m_delta_mid_parameter_value, 
                                       m_ros_interface->m_delta_right_active && m_ros_interface->m_delta_right_parameter_value
                                       );
        std::this_thread::sleep_for(std::chrono::milliseconds(2500));
    }

    std::map<uint8_t, std::vector<std::string>> error_registers = m_plc_helper->getErrorRegisters();

    if (ClassError::instance()->populateClassError(error_registers))
    {
        InternalEvent(ST_INTERMEDIATE);
    }
    else if (m_ros_interface->m_initialize_can)
    {
        InternalEvent(ST_RESET_CAN);
    }
}

ENTRY_DEFINE(PLCStateMachine, EntryStartupManual, NoEventData)
{
    ROS_INFO_STREAM("Entering State " << States::ST_STARTUP_MANUAL);
    m_plc_helper->writeState(7);
}
