#include <ros/ros.h>
#include "onestep_controller.h"

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "onestep_controller");
    ros::NodeHandle nh, pnh("~");

    OneStepController ostc = OneStepController(nh, pnh);

    ros::AsyncSpinner spinner(0);
    spinner.start();

    if (ostc.isShutdown())
    {
        ros::shutdown();
    }
    else
    {
        ostc.waitForSources();
        ros::waitForShutdown();
    }
}