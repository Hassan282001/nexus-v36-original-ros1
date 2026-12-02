#include <gtest/gtest.h>
#include <ros/ros.h>
#include "../include/geometry.h"
#include <geometry_msgs/Twist.h>

TEST(geometry_tests, dist_to_segement_test)
{
    double dist = Geometry::dist_to_segment({1, 0}, {1, 4}, {2, 2});

    ASSERT_DOUBLE_EQ(dist, 1.0);
}

TEST(geometry_tests, get_angle)
{
    double yaw = 1.0;

    double angle = Geometry::get_angle({1, 0}, {1, 4}, yaw);
    // allow 0.1% difference between cpp and python result
    ASSERT_LE(angle, 0.5707 * 1.001);
    ASSERT_GE(angle, 0.5707 * 0.999);
}

TEST(geometry_tests, normalize_angle)
{
    double pi = boost::math::constants::pi<double>();
    double angle = 9.0;

    double new_angle = Geometry::normalizeAngle(angle);

    ASSERT_GE(new_angle, -2 * pi);
    ASSERT_LE(new_angle, 2 * pi);
}

TEST(geometry_tests, compute_distance)
{

    double dist = Geometry::compute_distance({1, 0}, {1, 4});

    ASSERT_DOUBLE_EQ(dist, 4.0);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_geometry");
    return RUN_ALL_TESTS();
}