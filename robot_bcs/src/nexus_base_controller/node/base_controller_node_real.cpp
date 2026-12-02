#include "base_controller_real.hpp"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "nexus_base_controller_real");
    ros::NodeHandle nh, pnh("~");

    BaseControllerReal bc = BaseControllerReal(nh, pnh);
    bc.initializeThread();

    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();
}