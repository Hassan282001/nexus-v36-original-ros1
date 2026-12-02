#include "kinematics.hpp"
#include <memory>
#include <assert.h>
#include <gtest/gtest.h>
#include <cstdio>
#include <random>
#include <chrono>
#include "random_utility.hpp"

using namespace nexus_utility;
using namespace codian_td4_kinematics;

std::vector<Vec3> getVector(int n)
{
    std::vector<Vec3> vec;
    for (int i = 0; i < n; i++)
    {
        vec.push_back(Vec3(fRand(-0.4, 0.4), fRand(-0.4, 0.4), fRand(-0.56, -1.0)));
    }
    return vec;
}

TEST(ForwardInverse, test)
{
    std::unique_ptr<TD4_Codian> td = std::make_unique<TD4_Codian>(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), false);

    std::vector<Vec3> v = getVector(1000000);

    for (const auto &i : v)
    {
        Vec3 inputPose = i;
        Vec3 pose = inputPose;
        Vec3 joints;

        TD4_Codian::INVERSE_KINEMATIC_RESULT res = td->inverse_kinematics(pose, joints);

        if (res == TD4_Codian::INVERSE_KINEMATIC_RESULT::SUCCESS)
        {

            int r = td->forward_kinematics(joints, pose);
            ASSERT_NE(r, 0);
            ASSERT_NEAR(inputPose[0], pose[0], 1e-5);
            ASSERT_NEAR(inputPose[1], pose[1], 1e-5);
            ASSERT_NEAR(inputPose[2], pose[2], 1e-5);
        }
    }
}

int main(int argc, char *argv[])
{

    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();

    return 0;
}