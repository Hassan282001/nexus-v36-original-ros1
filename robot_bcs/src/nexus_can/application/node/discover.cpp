

#include "motor_drivers/motor_driver.h"

int main(int argc, char **argv)
{

    std::unique_ptr<kaco::Master> master;

    std::string busname = "canfast";
    std::string baudrate = "1M";

    if (argc > 1)
    {
        busname = std::string(argv[1]);
        std::cout << "busname: " << busname << '\n';
        if (busname == "canslow")
        {
            baudrate = "500K";
        }
    }

    master = std::make_unique<kaco::Master>();
    std::cout << "opening with " << busname << " at " << baudrate << std::endl;

    if (!master->start(busname, baudrate))
    {
        ROS_FATAL("starting bus failed");
        return 0;
    }

    master->discover_nodes();

    return 0;
}
