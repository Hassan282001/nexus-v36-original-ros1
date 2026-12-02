
#include "linear_algebra_utility_functions.h"
#include <gtest/gtest.h>
#include <ros/ros.h>

using namespace nexus_utility;

TEST(pointLine2, testPointLineDistance)
{
    double dist2;
    Vec3 a0;
    Vec3 b0;
    Vec3 b1;

    a0 = Vec3(0, 0, 0);
    b0 = Vec3(0, 0, 0);
    b1 = Vec3(0, 1, 0);
    dist2 = point_line_distance(a0, b0, b1);
    ASSERT_NEAR(dist2, 0, 1e-4);

    a0 = Vec3(1, 0, 0);
    b0 = Vec3(0, 0, 0);
    b1 = Vec3(0, 1, 0);
    dist2 = point_line_distance(a0, b0, b1);
    ASSERT_NEAR(dist2, 1, 1e-4);

    a0 = Vec3(0, -1, 0);
    b0 = Vec3(0, 0, 0);
    b1 = Vec3(0, 1, 0);
    dist2 = point_line_distance(a0, b0, b1);
    ASSERT_NEAR(dist2, 1, 1e-4);

    a0 = Vec3(1, -1, 0);
    b0 = Vec3(0, 0, 0);
    b1 = Vec3(0, 1, 0);
    dist2 = point_line_distance(a0, b0, b1);
    ASSERT_NEAR(dist2, sqrt(2), 1e-4);

    a0 = Vec3(0, 0, 1);
    b0 = Vec3(0, 0, 0);
    b1 = Vec3(0, 1, 0);
    dist2 = point_line_distance(a0, b0, b1);
    ASSERT_NEAR(dist2, 1, 1e-4);

    a0 = Vec3(1, 0, 1);
    b0 = Vec3(0, 0, 0);
    b1 = Vec3(0, 1, 0);
    dist2 = point_line_distance(a0, b0, b1);
    ASSERT_NEAR(dist2, sqrt(2), 1e-4);

    a0 = Vec3(1, 0, 1);
    b0 = Vec3(0, -1, 0);
    b1 = Vec3(0, 1, 0);
    dist2 = point_line_distance(a0, b0, b1);
    ASSERT_NEAR(dist2, sqrt(2), 1e-4);

}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_collision_class");
    return RUN_ALL_TESTS();
}