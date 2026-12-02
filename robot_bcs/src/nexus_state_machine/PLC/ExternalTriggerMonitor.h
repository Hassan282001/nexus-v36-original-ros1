#include "PLCHelper.h"
#include "PLCStateMachine.h"
#include "ClassError.h"
#include <vector>
#include <atomic>
#include <chrono>

class ExternalTriggerMonitor
{
private:
    std::shared_ptr<PLCStateMachine> m_statemachine;
    std::vector<std::thread> m_monitor_threads;

    std::atomic_bool m_terminate_monitor_threads;

    void heartBeatFunction();
    void recordMonitorFunction();
    void shutDownPressedMonitorFunction();
    void powerButtonPressedMonitorFunction();
    void criticalErrorMonitorFunction();
    void currentMonitorFunction();
    void lidarMonitorFunction();
    void batteryMonitorFunction();

    bool m_power_button_state;
    bool m_shutdown_button_state;

    bool m_manual_mode;

    std::mutex m_state_machine_mutex;

public:
    ExternalTriggerMonitor(std::shared_ptr<PLCStateMachine> smachine);
    ~ExternalTriggerMonitor();
    void bringUpThreads();
    void initialize(const std::string &ip_address, const int port);
};
