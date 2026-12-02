#include "PLCStateMachine.h"
#include "ExternalTriggerMonitor.h"
#include "ros_interface.h"
#include <ros/ros.h>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "state_machine_node");

    ros::NodeHandle nh, pnh("~");

    std::shared_ptr<ROSInterface> rosinterface = std::make_shared<ROSInterface>(nh, pnh);

    std::shared_ptr<PLCHelper> plc_helper = std::make_shared<PLCHelper>();

    std::shared_ptr<PLCStateMachine> plcstatemachine = std::make_shared<PLCStateMachine>(rosinterface, plc_helper);
    ExternalTriggerMonitor external_trigger_monitor(plcstatemachine);

    std::string ip_address = "85.85.85.24";
    int port = 502;

    external_trigger_monitor.initialize(ip_address, port);
    external_trigger_monitor.bringUpThreads();
    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();

    return 0;
}
