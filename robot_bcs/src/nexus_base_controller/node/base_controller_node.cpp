#include <ros/ros.h>
#include "base_controller.hpp"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "nexus_base_controller");
    ros::NodeHandle nh, pnh("~");

    BaseController bc;
    bc.initializeROS(nh, pnh);

    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();
}