

#include "motor_drivers/motor_driver.h"

int main(int argc, char **argv)
{

    std::unique_ptr<kaco::Master> master;

    std::string busname = "canslow";
    std::string baudrate = "500K";

    if (!master->start(busname, baudrate))
    {
        ROS_FATAL("starting bus failed");
        return 0;
    }

    master->discover_nodes();

    return 0;
}
