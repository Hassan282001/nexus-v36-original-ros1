#include "PLCStateMachine.h"

STATE_DEFINE(PLCStateMachine, Standby, NoEventData)
{
    ROS_INFO_STREAM("State Function: " << States::ST_STANDBY);
    m_current_state = "STANDBY";

    m_plc_software_error_printed = false;
    
    std::map<uint8_t, std::vector<std::string>> error_registers = m_plc_helper->getErrorRegisters();
    if (ClassError::instance()->populateClassError(error_registers))
    {
        InternalEvent(ST_INTERMEDIATE);
        m_actuator_initialize_success = false;
        return;
    }

    if (m_ros_interface->m_pause_robot_client->isServerConnected())
    {
        nexus_pause_control::PauseGoal goal;
        goal.pause = false;
        m_ros_interface->m_pause_robot_client->sendGoalAndWait(goal);
    }
    else
    {
        ROS_WARN("Robot pause client not connected");
    }

    m_plc_helper->writeState(2);

    m_plc_helper->enableDeltas(false, false, false);
    m_plc_helper->engageDeltaBrakes(true, true, true);

    m_plc_helper->enableHeight(false);
    m_plc_helper->enableSteering(false);
    m_plc_helper->enablePropulsionMotors(false);

    if (m_ros_interface->m_using_sevcon)
    {
        toggleSync("SEVCON", false);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    if (m_ros_interface->m_using_amc)
    {
        toggleSync("AMC", true);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        if (!m_ros_interface->initializeAllAMC())
        {
            InternalEvent(ST_DISABLED);
            m_actuator_initialize_success = false;
            return;
        }

        if (!m_ros_interface->amcStart())
        {
            InternalEvent(ST_DISABLED);
            m_actuator_initialize_success = false;
            return;
        }

        if (m_ros_interface->m_read_and_filter)
        {
            if (!m_ros_interface->readAndFilter())
            {
                InternalEvent(ST_DISABLED);
                m_actuator_initialize_success = false;
                return;
            }
        }

        if (!m_ros_interface->initializeBrakeService())
        {
            InternalEvent(ST_DISABLED);
            m_actuator_initialize_success = false;
            return;
        }
    }

    m_actuator_initialize_success = true;

    if (m_ros_interface->m_auto_start)
    {
        if (!(m_ros_interface->m_virtual_start_server.has_value()))
        {
            ros::NodeHandle &n = m_ros_interface->retrievePublicHandle();
            m_ros_interface->m_virtual_start_server = std::make_optional(n.advertiseService("virtual_start", &PLCStateMachine::virtualStartServiceCb, this));
        }
    }
}

EXIT_DEFINE(PLCStateMachine, ExitStandby)
{
    ROS_INFO_STREAM("Exiting State " << States::ST_STANDBY);

    std::map<uint8_t, std::vector<std::string>> error_registers = m_plc_helper->getErrorRegisters();
    if (ClassError::instance()->populateClassError(error_registers))
    {
        return;
    }

    if (!m_actuator_initialize_success)
        return;

    struct OptionParameter
    {
        std::string name;
        bool &value;
    };

    std::vector<OptionParameter> optionParameters = {
        {"Turn on lights", m_ros_interface->m_turn_on_lights},
        {"Turn on Compressor", m_ros_interface->m_enable_air_compressor},
        {"AMC Group", m_ros_interface->m_using_amc},
        {"SEVCON Group", m_ros_interface->m_using_sevcon},
        {"LINAK Steering Group", m_ros_interface->m_using_steering_linak},
        {"LINAK Height Group", m_ros_interface->m_using_height_linak}};

    auto processUserInput = [](const std::string &question, bool &option)
    {
        ROS_WARN((question + "? Press y").c_str());
        char input;
        std::cin >> input;
        option = (input == 'y');
    };

    if (m_plc_helper->isManualMode() && !(m_ros_interface->m_auto_start))
    {
        ROS_INFO("Manual Mode!");

        for (auto &option : optionParameters)
        {
            processUserInput(option.name, option.value);
        }
    }
    else if (m_ros_interface->m_auto_start) // auto_start used in Portainer Stacks
    {
        ROS_INFO("Auto Start!");
        m_ros_interface->m_enable_air_compressor = false;
        m_ros_interface->m_using_amc = false;
        m_ros_interface->m_using_sevcon = true;
        m_ros_interface->m_using_steering_linak = true;
        m_ros_interface->m_using_height_linak = true;
    }
    else
    {
        ROS_INFO("Auto Mode!");
        m_ros_interface->m_turn_on_lights = true;
        m_ros_interface->m_using_amc = true;
        m_ros_interface->m_using_sevcon = true;
        m_ros_interface->m_using_steering_linak = true;
        m_ros_interface->m_using_height_linak = true;
    }

    ROS_INFO_STREAM("using compressor " << m_ros_interface->m_enable_air_compressor);
    ROS_INFO_STREAM("using lights " << m_ros_interface->m_turn_on_lights);
    ROS_INFO_STREAM("using amc " << m_ros_interface->m_using_amc);
    ROS_INFO_STREAM("using sevcon " << m_ros_interface->m_using_sevcon);
    ROS_INFO_STREAM("using steering linak " << m_ros_interface->m_using_steering_linak);
    ROS_INFO_STREAM("using height linak " << m_ros_interface->m_using_height_linak);

    if (m_ros_interface->m_using_amc)
    {
        if (m_ros_interface->m_delta_setter_client.exists())
        {

            nexus_delta_setter::setDeltaActivityRequest rqt;
            nexus_delta_setter::setDeltaActivityResponse resp;

            rqt.delta_left = m_ros_interface->m_delta_left_active && m_ros_interface->m_delta_left_parameter_value;
            rqt.delta_mid = m_ros_interface->m_delta_mid_active && m_ros_interface->m_delta_mid_parameter_value;
            rqt.delta_right = m_ros_interface->m_delta_right_active && m_ros_interface->m_delta_right_parameter_value;

            m_ros_interface->m_delta_setter_client.call(rqt, resp);
        }
        else
        {
            throw std::runtime_error("[ROSInterface::readAndFilter]: delta setter server does not exist");
        }
    }
    else
    {
        if (m_ros_interface->m_delta_setter_client.exists())
        {

            nexus_delta_setter::setDeltaActivityRequest rqt;
            nexus_delta_setter::setDeltaActivityResponse resp;

            rqt.delta_left = false;
            rqt.delta_mid = false;
            rqt.delta_right = false;

            m_ros_interface->m_delta_setter_client.call(rqt, resp);
        }
        else
        {
            throw std::runtime_error("[ROSInterface::readAndFilter]: delta setter server does not exist");
        }
    }
}
