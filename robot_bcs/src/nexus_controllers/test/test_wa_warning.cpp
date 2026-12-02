#include <ros/ros.h>
#include <gtest/gtest.h>
#include <iostream>
#include <weed_assigner.h>

TEST(WeedAssigner, tes1)
{
    ros::NodeHandle nh, pnh("~");
    std::shared_ptr<WeedAssigner> wa = std::make_shared<WeedAssigner>(nh, pnh, true);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_weed_assigneer");
    return RUN_ALL_TESTS();
}