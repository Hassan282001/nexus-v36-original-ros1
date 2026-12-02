#include <ros/ros.h>
#include <nexus_action_service_definition/writePLCRegister.h>
#include <nexus_action_service_definition/writePLCRegisterResponse.h>
#include <nexus_action_service_definition/writePLCRegisterRequest.h>
#include <thread>
#include <chrono>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "toggle_register");

    ros::NodeHandle nh, pnh("~");

    int reg;
    pnh.getParam("register", reg);

    ros::ServiceServer server;
    ros::ServiceClient client = nh.serviceClient<nexus_action_service_definition::writePLCRegister>("write_plc_register");

    if (!client.waitForExistence(ros::Duration(5)))
    {
        ROS_ERROR("Failed to find server");
        return -1;
    }

    int i = 0;
    while (ros::ok())
    {
        nexus_action_service_definition::writePLCRegisterRequest rqt;
        nexus_action_service_definition::writePLCRegisterRequest resp;

        if (i % 2)
        {
            rqt.reg = reg;
            rqt.value = 1;
            client.call(rqt, resp);
        }
        else
        {
            rqt.reg = reg;
            rqt.value = 0;
            client.call(rqt, resp);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        i++;
    }

    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();

    return 0;
}