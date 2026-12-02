#include <ros/ros.h>
#include <gtest/gtest.h>
#include "target_prioritization.h"

nexus_msgs::objectPoints create_objects(std::vector<std::vector<double>> points)
{
    nexus_msgs::objectPoints pts;
    for (auto &p : points)
    {
        nexus_msgs::objectPoint pt;
        pt.base = {p[0], p[1], p[2]};
        pt.delta = {p[0], p[1], p[2]};
        pts.boxes.push_back(pt);
    }
    return pts;
}

TEST(PreviousPointCheckerTests, simple_no_crops)
{
    TargetPrioritization tp;
    geometry_msgs::Point gripper;
    tp.add<DistanceFromBackFunction>(1);
    nexus_msgs::objectPoints weeds = create_objects({
        {-10, -10, -10},
        {0, 0, 0},
    });
    auto [i, w] = tp.compute(weeds, gripper);
    ASSERT_EQ(i, 0);
    ASSERT_EQ(w, false);
}

TEST(PreviousPointCheckerTests, simple_crops_and_weeds)
{
    TargetPrioritization tp;
    geometry_msgs::Point gripper;
    tp.add<DistanceFromBackFunction>(1);
    nexus_msgs::objectPoints weeds = create_objects({
        {-10, -10, -10},
    });
    nexus_msgs::objectPoints crops = create_objects({
        {0, 0, 0},
    });
    {
        auto [i, w] = tp.compute(weeds, crops, gripper);
        ASSERT_EQ(i, 0);
        ASSERT_EQ(w, false);
    }
    weeds = create_objects({
        {0, 0, 0},
    });
    crops = create_objects({
        {-10, -10, -10},
    });
    {
        auto [i, w] = tp.compute(weeds, crops, gripper);
        ASSERT_EQ(i, 0);
        ASSERT_EQ(w, true);
    }
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    //ros::init(argc, argv, "test_target_prioritization");
    return RUN_ALL_TESTS();
}