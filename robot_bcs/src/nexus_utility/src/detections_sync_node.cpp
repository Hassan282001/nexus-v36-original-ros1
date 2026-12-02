#include "detections_sync.h"

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "detections_node");
    ros::NodeHandle nh, pnh("~");
    DetectionsSync ds(nh, pnh);
    ros::spin();
    return 0;
}