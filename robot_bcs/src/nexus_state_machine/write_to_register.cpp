#include "PLCStateMachine.h"
#include "ExternalTriggerMonitor.h"

int main(void)
{

    std::unique_ptr<PLCStateMachine> plcstatemachine = std::make_unique<PLCStateMachine>();
    ExternalTriggerMonitor external_trigger_monitor(plcstatemachine);

    std::string ip_address = "192.168.0.100";
    int port = 502;

    ModbusInterface::instance()->connectToPLC(ip_address, port);

    return 0;
}