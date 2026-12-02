#include "weed_assigner.h"

/*Entry Point*/
int main(int argc, char *argv[])
{
    ros::init(argc, argv, "weed_assigneer");
    ros::NodeHandle nh, pnh("~");

    WeedAssigner wa(nh, pnh);
    ros::spin();
    return 0;
}