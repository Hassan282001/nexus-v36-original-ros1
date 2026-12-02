#include "gripper_optimization.hpp"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "gripper_optimization_node");
    ros::NodeHandle nh, pnh("~");
    GripperOptimization opt = GripperOptimization(nh, pnh);
    ros::spin();
    return 0;
}