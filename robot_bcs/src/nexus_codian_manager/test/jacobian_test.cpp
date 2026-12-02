#include "kinematics.hpp"
#include "vec_types/vec.h"
#include <math.h>
#include <gtest/gtest.h>
#include <random>
#include <chrono>
#include "random_utility.hpp"
using namespace nexus_utility;

using namespace codian_td4_kinematics;

TEST(Jacobian, Test1)
{
    TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), true);

    Vec3 joints = {0, 0, 0};
    Vec3 pose;

    codian.forward_kinematics(joints, pose);

    Vec3 pose_d = {0, 0, 0};
    Vec3 joints_d;
    codian.velocityInverseKinematics(pose, joints, pose_d, joints_d);

    Vec3 ret_pose_d;
    codian.velocityForwardKinematics(pose, joints, ret_pose_d, joints_d);

    ASSERT_FLOAT_EQ(ret_pose_d[0], pose_d[0]);
    ASSERT_FLOAT_EQ(ret_pose_d[1], pose_d[1]);
    ASSERT_FLOAT_EQ(ret_pose_d[2], pose_d[2]);
}

TEST(Jacobian, Test2)
{
    TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), true);

    Vec3 joints = {0, 0, 0};
    Vec3 pose;

    codian.forward_kinematics(joints, pose);

    Vec3 pose_d = {0.2, 0, 0};
    Vec3 joints_d;
    codian.velocityInverseKinematics(pose, joints, pose_d, joints_d);

    Vec3 ret_pose_d;
    codian.velocityForwardKinematics(pose, joints, ret_pose_d, joints_d);

    ASSERT_FLOAT_EQ(ret_pose_d[0], pose_d[0]);
    ASSERT_FLOAT_EQ(ret_pose_d[1], pose_d[1]);
    ASSERT_FLOAT_EQ(ret_pose_d[2], pose_d[2]);
}

TEST(Jacobian, Test3)
{
    int i = 1;
    while (i < 200)
    {
        TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), true);

        Vec3 joints = {fRand(-0.2, 0.4), fRand(-0.2, 0.4), fRand(-0.2, 0.4)};
        Vec3 pose;

        codian.forward_kinematics(joints, pose);

        Vec3 pose_d = {fRand(-0.2, 0.2), fRand(-0.2, 0.2), fRand(-0.2, 0.2)};
        Vec3 joints_d;
        codian.velocityInverseKinematics(pose, joints, pose_d, joints_d);

        Vec3 ret_pose_d;
        codian.velocityForwardKinematics(pose, joints, ret_pose_d, joints_d);

        ASSERT_FLOAT_EQ(ret_pose_d[0], pose_d[0]);
        ASSERT_FLOAT_EQ(ret_pose_d[1], pose_d[1]);
        ASSERT_FLOAT_EQ(ret_pose_d[2], pose_d[2]);
        i++;
    }
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}