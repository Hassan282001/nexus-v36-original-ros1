#include "radius_filter.h"

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "radius_filter_node");
    ros::NodeHandle n;
    ros::NodeHandle n_priv("~");

    RadiusFilter rf(n, n_priv);
    ros::spin();
    return 0;
}