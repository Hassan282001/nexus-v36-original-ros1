#include "frontend/ros_frontend.h"
#include <ros/ros.h>

#include <ros/console.h>
#include <log4cxx/logger.h>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "main_motor_node");
    ros::NodeHandle nh, pnh("~");

    RosFrontEnd frontend = RosFrontEnd(nh, pnh);

    frontend.initialize();
    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();
    return 0;
}