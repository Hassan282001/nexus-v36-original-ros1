#include "gtest/gtest.h"
#include <eigen3/Eigen/Dense>
#include "random_utility.hpp"
using namespace nexus_utility;

double normalize_angle(double phi)
{

    // Normalize phi to be between -pi and pi
    while (phi > M_PI)
    {
        phi = phi - 2 * M_PI;
    }

    while (phi < -M_PI)
    {
        phi = phi + 2 * M_PI;
    }
    return phi;
}

Eigen::VectorXd getGPSPose(const Eigen::VectorXd left_base_to_gps, const Eigen::VectorXd right_base_to_gps, const Eigen::VectorXd left_gps_position, const Eigen::VectorXd right_gps_position)
{
    Eigen::VectorXd pose = Eigen::VectorXd::Zero(3);

    Eigen::VectorXd l_to_r_ext = Eigen::VectorXd::Zero(3);
    l_to_r_ext = left_base_to_gps - right_base_to_gps;
    double extrinsic_angle = atan2(l_to_r_ext(1), l_to_r_ext(0));

    Eigen::VectorXd l_to_r = Eigen::VectorXd::Zero(3);
    l_to_r = left_gps_position - right_gps_position;
    double enu_angle = atan2(l_to_r(1), l_to_r(0));

    enu_angle = enu_angle - M_PI / 2;
    enu_angle += (M_PI / 2 - extrinsic_angle);

    Eigen::VectorXd position = Eigen::VectorXd::Zero(3);

    Eigen::Matrix4d l_base_to_gps;
    l_base_to_gps << 1, 0, 0, left_base_to_gps(0),
        0, 1, 0, left_base_to_gps(1),
        0, 0, 1, left_base_to_gps(2),
        0, 0, 0, 1;

    Eigen::Matrix4d l_base_to_gps_inv;
    l_base_to_gps_inv << 1, 0, 0, -left_base_to_gps(0),
        0, 1, 0, -left_base_to_gps(1),
        0, 0, 1, -left_base_to_gps(2),
        0, 0, 0, 1;

    Eigen::Matrix4d l_world_to_gps;
    l_world_to_gps << cos(enu_angle), -sin(enu_angle), 0, left_gps_position(0),
        sin(enu_angle), cos(enu_angle), 0, left_gps_position(1),
        0, 0, 1, left_gps_position(2),
        0, 0, 0, 1;

    Eigen::Matrix4d l_world_to_base = l_world_to_gps * l_base_to_gps_inv;

    position << l_world_to_base(0, 3), l_world_to_base(1, 3), l_world_to_base(2, 3);
    enu_angle = normalize_angle(enu_angle);
    pose << position(0), position(1), enu_angle;

    return pose;
}

/*
X: 0
Y: 0
YAW: 0
*/
TEST(TwoDGPSTest, AtOriginTest1)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 0, 1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 0, -1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

TEST(TwoDGPSTest, AtOriginTest2)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 1, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << -1, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 1, 1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << -1, -1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

TEST(TwoDGPSTest, AtOriginTest3)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << -1, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 1, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << -1, 1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 1, -1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

TEST(TwoDGPSTest, AtOriginTest4)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 1, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 1, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 1, 1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 1, -1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

TEST(TwoDGPSTest, AtOriginTest5)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << -1, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << -1, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << -1, 1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << -1, -1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

TEST(TwoDGPSTest, AtOriginTest6)
{

    for (int i = 0; i < 10; i++)
    {
        double left_x = fRand(-2, 2);
        double left_y = fRand(-2, 2);
        double left_z = fRand(-2, 2);

        double right_x = fRand(-2, 2);
        double right_y = fRand(-2, 2);
        double right_z = fRand(-2, 2);

        Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
        left_base_to_gps << left_x, left_y, left_z;

        Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
        right_base_to_gps << right_x, right_y, right_z;

        Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
        left_gps_position << left_x, left_y, left_z;

        Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
        right_gps_position << right_x, right_y, right_z;

        Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
        ASSERT_NEAR(pose(0), 0, 1e-5);
        ASSERT_NEAR(pose(1), 0, 1e-5);
        ASSERT_NEAR(pose(2), 0, 1e-5);
    }
}

/*
X: 0
Y: 0
YAW: -M_PI
*/
TEST(TwoDGPSTest, AtOriginTest7)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 0, -1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 0, 1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_TRUE(pi_or_neg_pi);
}

TEST(TwoDGPSTest, AtOriginTest8)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 1, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 1, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << -1, -1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << -1, 1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_TRUE(pi_or_neg_pi);
}

TEST(TwoDGPSTest, AtOriginTest9)
{

    double left_x = fRand(-2, 2);
    double left_y = fRand(-2, 2);
    double left_z = fRand(-2, 2);

    double right_x = fRand(-2, 2);
    double right_y = fRand(-2, 2);
    double right_z = fRand(-2, 2);

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << left_x, left_y, left_z;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << right_x, right_y, right_z;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << -left_x, -left_y, -left_z;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << -right_x, -right_y, -right_z;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_TRUE(pi_or_neg_pi);
}

/*
X: 1
Y: 0
YAW: 0
*/
TEST(TwoDGPSTest, OffsetTest1)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 1, 1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 1, -1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 1, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

/*
X: 1
Y: 1
YAW: 0
*/
TEST(TwoDGPSTest, OffsetTest2)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 1, 2, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 1, 0, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 1, 1e-5);
    ASSERT_NEAR(pose(1), 1, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

/*
X: 0
Y: 1
YAW: 0
*/
TEST(TwoDGPSTest, OffsetTest3)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 0, 2, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 0, 0, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 1, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

/*
X: 0
Y: -1
YAW: 0
*/
TEST(TwoDGPSTest, OffsetTest4)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 0, 0, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 0, -2, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), -1, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

/*
X: -1
Y: -1
YAW: 0
*/
TEST(TwoDGPSTest, OffsetTest5)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << -1, 0, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << -1, -2, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), -1, 1e-5);
    ASSERT_NEAR(pose(1), -1, 1e-5);
    ASSERT_NEAR(pose(2), 0, 1e-5);
}

/*
X: 1
Y: 0
YAW: M_PI
*/
TEST(TwoDGPSTest, OffsetTest6)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 1, -1, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 1, 1, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 1, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_TRUE(pi_or_neg_pi);
}

/*
X: 1
Y: 1
YAW: M_PI
*/
TEST(TwoDGPSTest, OffsetTest7)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 1, 0, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 1, 2, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 1, 1e-5);
    ASSERT_NEAR(pose(1), 1, 1e-5);
    ASSERT_TRUE(pi_or_neg_pi);
}

/*
X: 0
Y: 1
YAW: M_PI
*/
TEST(TwoDGPSTest, OffsetTest8)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 0, 0, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 0, 2, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 1, 1e-5);
    ASSERT_TRUE(pi_or_neg_pi);
}

/*
X: 0
Y: -1
YAW: M_PI
*/
TEST(TwoDGPSTest, OffsetTest9)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << 0, -2, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << 0, 0, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), -1, 1e-5);
    ASSERT_TRUE(pi_or_neg_pi);
}

/*
X: -1
Y: -1
YAW: M_PI
*/
TEST(TwoDGPSTest, OffsetTest10)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << -1, -2, 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << -1, 0, 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    bool pi_or_neg_pi = (pose(2) - M_PI < 1e-5) || (pose(2) + M_PI < 1e-5);
    ASSERT_NEAR(pose(0), -1, 1e-5);
    ASSERT_NEAR(pose(1), -1, 1e-5);
    ASSERT_TRUE(pi_or_neg_pi);
}

TEST(TwoDGPSTest, Angle45)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << cos(M_PI / 4), sin(M_PI / 4), 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << -cos(M_PI / 4), -sin(M_PI / 4), 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_NEAR(pose(2), -M_PI / 4, 1e-5);
}

TEST(TwoDGPSTest, Angle45_2)
{

    Eigen::VectorXd left_base_to_gps = Eigen::VectorXd::Zero(3);
    left_base_to_gps << 0, 1, 0;

    Eigen::VectorXd right_base_to_gps = Eigen::VectorXd::Zero(3);
    right_base_to_gps << 0, -1, 0;

    Eigen::VectorXd left_gps_position = Eigen::VectorXd::Zero(3);
    left_gps_position << -cos(M_PI / 4), sin(M_PI / 4), 0;

    Eigen::VectorXd right_gps_position = Eigen::VectorXd::Zero(3);
    right_gps_position << cos(M_PI / 4), -sin(M_PI / 4), 0;

    Eigen::VectorXd pose = getGPSPose(left_base_to_gps, right_base_to_gps, left_gps_position, right_gps_position);
    ASSERT_NEAR(pose(0), 0, 1e-5);
    ASSERT_NEAR(pose(1), 0, 1e-5);
    ASSERT_NEAR(pose(2), M_PI / 4, 1e-5);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
