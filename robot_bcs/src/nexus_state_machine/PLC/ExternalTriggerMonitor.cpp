#include "ExternalTriggerMonitor.h"

ExternalTriggerMonitor::ExternalTriggerMonitor(std::shared_ptr<PLCStateMachine> smachine)
    : m_statemachine(smachine)
{
    m_terminate_monitor_threads = false;
    m_power_button_state = false;
    m_shutdown_button_state = false;
}

ExternalTriggerMonitor::~ExternalTriggerMonitor()
{
    m_terminate_monitor_threads = true;
    for (std::thread &th : m_monitor_threads)
    {
        if (th.joinable())
            th.join();
    }
}

void ExternalTriggerMonitor::initialize(const std::string &ip_address, const int port)
{
    ModbusInterface::instance()->connectToPLC(ip_address, port);

    std::thread th_heartbeat([this]()
                             { this->heartBeatFunction(); });
    m_monitor_threads.push_back(std::move(th_heartbeat));

    m_statemachine->m_plc_helper->virtualStart();
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    m_statemachine->softInitialize();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
}

void ExternalTriggerMonitor::bringUpThreads()
{

    std::thread th_power_button_pressed([this]()
                                        { this->powerButtonPressedMonitorFunction(); });
    m_monitor_threads.push_back(std::move(th_power_button_pressed));

    std::thread th_shutdown_pressed([this]()
                                    { this->shutDownPressedMonitorFunction(); });
    m_monitor_threads.push_back(std::move(th_shutdown_pressed));

    std::thread th_critical_error_occured([this]()
                                          { this->criticalErrorMonitorFunction(); });
    m_monitor_threads.push_back(std::move(th_critical_error_occured));

    std::thread th_battery_monitor_voltage([this]()
                                           { this->batteryMonitorFunction(); });
    m_monitor_threads.push_back(std::move(th_battery_monitor_voltage));

    std::thread th_lidar_monitor_object_detection([this]()
                                           { this->lidarMonitorFunction(); });
    m_monitor_threads.push_back(std::move(th_lidar_monitor_object_detection));

    // std::thread th_current_monitor([this](){ this->currentMonitorFunction(); });
    // m_monitor_threads.push_back(std::move(th_current_monitor));
}

void ExternalTriggerMonitor::heartBeatFunction()
{

    ros::Rate r(6);

    while (ros::ok())
    {
        if (m_terminate_monitor_threads)
            return;

        m_statemachine->m_plc_helper->sendHeartbeat();
        r.sleep();
    }
}

void ExternalTriggerMonitor::shutDownPressedMonitorFunction()
{
    ros::Rate r(4);

    while (ros::ok())
    {
        if (m_terminate_monitor_threads)
            return;

        if (m_statemachine->m_plc_helper->isShutDownPressed())
        {

            if (!m_shutdown_button_state)
                m_statemachine->shutDownPressed();
            m_shutdown_button_state = true;
        }
        else
        {
            m_shutdown_button_state = false;
        }

        r.sleep();
    }
}

void ExternalTriggerMonitor::powerButtonPressedMonitorFunction()
{

    ros::Rate r(4);

    while (ros::ok())
    {
        if (m_terminate_monitor_threads)
            return;

        if (m_statemachine->m_plc_helper->isPowerButtonPressed() && !m_power_button_state)
        {
            m_power_button_state = true;
            m_statemachine->powerButtonON();
        }
        else
        {
            m_power_button_state = false;
        }

        r.sleep();
    }
}

void ExternalTriggerMonitor::criticalErrorMonitorFunction()
{
    ros::Rate r(5);

    while (ros::ok())
    {
        if (m_terminate_monitor_threads)
            return;

        std::map<uint8_t, std::vector<std::string>> error_registers = m_statemachine->m_plc_helper->getErrorRegisters();

        if (ClassError::instance()->populateClassError(error_registers))
        {
            m_statemachine->criticalError();
        }

        r.sleep();
    }
}

void ExternalTriggerMonitor::batteryMonitorFunction()
{
    ros::Rate r(0.25);

    while (ros::ok())
    {
        if (m_terminate_monitor_threads)
            return;

        uint16_t v = m_statemachine->m_plc_helper->batteryVoltage();
        double v_d = static_cast<double>(v) * 0.01; // TODO this scaling should happen off robot
        m_statemachine->m_ros_interface->publishBatteryVoltage(v_d);

        r.sleep();
    }
}

void ExternalTriggerMonitor::currentMonitorFunction()
{
    ros::Rate r(5);

    while (ros::ok()) 
    {
        if (m_terminate_monitor_threads)
            return;

        uint16_t current67 = m_statemachine->m_plc_helper->current67();
        uint16_t current69 = m_statemachine->m_plc_helper->current69();
        uint16_t current71 = m_statemachine->m_plc_helper->current71();
        uint16_t current73 = m_statemachine->m_plc_helper->current73();

        m_statemachine->m_ros_interface->publishCurrents(current67, current69, current71, current73);

        r.sleep();
    }
}

void ExternalTriggerMonitor::lidarMonitorFunction()
{
    ros::Rate r(5);

    while (ros::ok()) 
    {
        if (m_terminate_monitor_threads)
            return;

        bool objectDetectedByFrontLidar = m_statemachine->m_plc_helper->frontLidar();
        bool objectDetectedByRearLidar = m_statemachine->m_plc_helper->rearLidar();

        m_statemachine->m_ros_interface->publishFrontLidar(objectDetectedByFrontLidar);
        m_statemachine->m_ros_interface->publishRearLidar(objectDetectedByRearLidar);

        r.sleep();
    }
}


