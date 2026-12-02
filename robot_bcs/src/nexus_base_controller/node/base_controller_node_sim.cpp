#include "base_controller_sim.hpp"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "nexus_base_controller_sim");
    ros::NodeHandle nh, pnh("~");

    BaseControllerSim bc = BaseControllerSim(nh, pnh);
    bc.initializeThread();

    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();
}