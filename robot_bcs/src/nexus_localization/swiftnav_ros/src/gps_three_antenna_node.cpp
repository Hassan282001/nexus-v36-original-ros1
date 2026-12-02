
#include "gps_three_antenna.hpp"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "gps_three_antenna");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    GPSThreeAntenna gps_interface(nh, pnh);
    ros::spin();
    return 0;
}
