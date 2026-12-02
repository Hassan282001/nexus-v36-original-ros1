#include "weed_isolator.h"

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "weed_isolator");

    ros::NodeHandle nh, pnh("~");
    WeedIsolator wi(nh, pnh);

    ros::spin();
    return 0;
}