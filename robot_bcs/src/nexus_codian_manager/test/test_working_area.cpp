#include "kinematics.hpp"
#include "vec_types/vec.h"
#include <math.h>
#include <gtest/gtest.h>
using namespace codian_td4_kinematics;

bool debug = true;
TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), debug);
bool ret;
double out = 0.01;

/* Top of workspace */
// Inside extremes
TEST(TopExtreme, in_04_0_n0566)
{
    ret = codian.workspace_limit_interface(-0.4, 0, -0.566);
    ASSERT_TRUE(ret);
}

TEST(TopExtreme, in_035_0_n0566)
{
    ret = codian.workspace_limit_interface(0.35, 0, -0.566);
    ASSERT_TRUE(ret);
}

TEST(TopExtreme, in_018_0375_n0566)
{
    ret = codian.workspace_limit_interface(0.180, 0.3572, -0.566);
    ASSERT_TRUE(ret);
}

TEST(TopExtreme, in_018_n0375_n0566)
{
    ret = codian.workspace_limit_interface(0.180, -0.3572, -0.566);
    ASSERT_TRUE(ret);
}

TEST(TopExtreme, in_0_04_n0566)
{
    ret = codian.workspace_limit_interface(0, 0.4, -0.566);
    ASSERT_TRUE(ret);
}

TEST(TopExtreme, in_0_n04_n0566)
{
    ret = codian.workspace_limit_interface(0, -0.4, -0.566);
    ASSERT_TRUE(ret);
}

//===============================================================
// Outside extremes

TEST(TopExtreme, out_04_0_n0566)
{
    ret = codian.workspace_limit_interface(-0.4 - out, 0, -0.566);
    ASSERT_FALSE(ret);
}

TEST(TopExtreme, out_035_0_n0566)
{
    ret = codian.workspace_limit_interface(0.35 + out, 0, -0.566);
    ASSERT_FALSE(ret);
}

TEST(TopExtreme, out_018_0375_n0566)
{
    ret = codian.workspace_limit_interface(0.180, 0.357 + out, -0.566);
    ASSERT_FALSE(ret);
}

TEST(TopExtreme, out_018_n0375_n0566)
{
    ret = codian.workspace_limit_interface(0.180, -0.357 - out, -0.566);
    ASSERT_FALSE(ret);
}

TEST(TopExtreme, out_0_04_n0566)
{
    ret = codian.workspace_limit_interface(0, 0.4 + out, -0.566);
    ASSERT_FALSE(ret);
}

TEST(TopExtreme, out_0_n04_n0566)
{
    ret = codian.workspace_limit_interface(0, -0.4 - out, -0.566);
    ASSERT_FALSE(ret);
}

//===============================================================
//===============================================================

/* Middle of workspace */
// Inside extremes
TEST(MiddleExtremes, in_04_0_n0816)
{
    ret = codian.workspace_limit_interface(-0.4, 0, -0.816);
    ASSERT_TRUE(ret);
}

TEST(MiddleExtremes, in_035_0_n0766)
{
    ret = codian.workspace_limit_interface(0.35, 0, -0.766);
    ASSERT_TRUE(ret);
}

TEST(MiddleExtremes, in_018_0375_n0766)
{
    ret = codian.workspace_limit_interface(0.180, 0.3572, -0.766);
    ASSERT_TRUE(ret);
}

TEST(MiddleExtremes, in_018_n0375_n0766)
{
    ret = codian.workspace_limit_interface(0.180, -0.3572, -0.766);
    ASSERT_TRUE(ret);
}

TEST(MiddleExtremes, in_0_04_n0816)
{
    ret = codian.workspace_limit_interface(0, 0.4, -0.816);
    ASSERT_TRUE(ret);
}

TEST(MiddleExtremes, in_0_n04_n0816)
{
    ret = codian.workspace_limit_interface(0, -0.4, -0.816);
    ASSERT_TRUE(ret);
}

//===============================================================
// Outside extremes

TEST(MiddleExtremes, out_04_0_n0816)
{
    ret = codian.workspace_limit_interface(-0.4 - out, 0, -0.816);
    ASSERT_FALSE(ret);
}

TEST(MiddleExtremes, out_035_0_n0766)
{
    ret = codian.workspace_limit_interface(0.35 + out, 0, -0.766);
    ASSERT_FALSE(ret);
}

TEST(MiddleExtremes, out_018_0375_n0766)
{
    ret = codian.workspace_limit_interface(0.180, 0.357 + out, -0.766);
    ASSERT_FALSE(ret);
}

TEST(MiddleExtremes, out_018_n0375_n0766)
{
    ret = codian.workspace_limit_interface(0.180, -0.357 - out, -0.766);
    ASSERT_FALSE(ret);
}

TEST(MiddleExtremes, out_0_04_n0816)
{
    ret = codian.workspace_limit_interface(0, 0.4 + out, -0.816);
    ASSERT_FALSE(ret);
}

TEST(MiddleExtremes, out_0_n04_n0816)
{
    ret = codian.workspace_limit_interface(0, -0.4 - out, -0.816);
    ASSERT_FALSE(ret);
}

//===============================================================
//===============================================================

/* Bottom of workspace */
// Inside extremes
TEST(BottomExtremes, in_n0257_0_n0916)
{
    // ret = codian.workspace_limit_interface(-0.2572, 0, -0.916);
    ret = codian.workspace_limit_interface(-0.257, 0, -0.915);
    ASSERT_TRUE(ret);
    ret = codian.workspace_limit_interface(-0.257, 0, -0.917);
    ASSERT_FALSE(ret);
}

TEST(BottomExtremes, in_n015_0_n0916)
{
    ret = codian.workspace_limit_interface(0.15, 0, -0.915);
    ASSERT_TRUE(ret);
    ret = codian.workspace_limit_interface(0.15, 0, -0.917);
    ASSERT_FALSE(ret);
}

TEST(BottomExtremes, in_0_0257_n0916)
{
    ret = codian.workspace_limit_interface(0, 0.2572, -0.916);
    ASSERT_FALSE(ret);
    ret = codian.workspace_limit_interface(0, 0.2572, -0.915);
    ASSERT_TRUE(ret);
}

TEST(BottomExtremes, in_0_n0257_n0916)
{
    ret = codian.workspace_limit_interface(0, -0.2572, -0.916);
    ASSERT_FALSE(ret);
    ret = codian.workspace_limit_interface(0, -0.2572, -0.915);
    ASSERT_TRUE(ret);
}

//===============================================================
// Outside extremes
TEST(BottomExtremes, out_n025_0_n0916)
{
    ret = codian.workspace_limit_interface(-0.2572 - out, 0, -0.916);
    ASSERT_FALSE(ret);
}

TEST(BottomExtremes, out_n015_0_n0916)
{
    ret = codian.workspace_limit_interface(0.15 + out, 0, -0.916);
    ASSERT_FALSE(ret);
}

/* TEST(BottomExtremes, out_0075_0yy_n0916)
{
    ret = codian.workspace_limit_interface(0.075, sqrt((0.2752*0.2752)-(0.075*0.075))+out, -0.916);
    ASSERT_FALSE(ret);
}

TEST(BottomExtremes, out_0075_n0yy_n0916)
{
    ret = codian.workspace_limit_interface(0.075, -sqrt((0.2752*0.2752)-(0.075*0.075))-out, -0.916);
    ASSERT_FALSE(ret);
} */

TEST(BottomExtremes, out_0_0257_n0916)
{
    ret = codian.workspace_limit_interface(0, 0.2572 + out, -0.916);
    ASSERT_FALSE(ret);
}

TEST(BottomExtremes, out_0_n0257_n0916)
{
    ret = codian.workspace_limit_interface(0, -0.2572 - out, -0.916);
    ASSERT_FALSE(ret);
}

//===============================================================

TEST(AreaChecker, wallTest)
{
    std::vector<std::pair<double, double>> wall_points;
    wall_points.push_back(std::make_pair(0.2, -2));
    wall_points.push_back(std::make_pair(0.2, 2));

    TD4_Codian codian = TD4_Codian(wall_points, wall_points, true);

    bool ret;
    ret = codian.workspace_limit_interface(0.25, 0, -0.65);
    ASSERT_FALSE(ret);
}

TEST(AreaChecker, wallTest2)
{
    std::vector<std::pair<double, double>> wall_points;
    wall_points.push_back(std::make_pair(-2, 0.2));
    wall_points.push_back(std::make_pair(2, 0.2));

    TD4_Codian codian = TD4_Codian(wall_points, wall_points, true);

    bool ret;
    ret = codian.workspace_limit_interface(0, 0.25, -0.65);
    ASSERT_FALSE(ret);
}

///

/* Middle of workspace */
// Inside extremes
TEST(ConeExtremes, t1)
{
    ret = codian.workspace_limit_interface(0.3, 0, -0.566 - 0.3);
    ASSERT_FALSE(ret);
}

TEST(ConeExtremes, t2)
{
    ret = codian.workspace_limit_interface(-0.35, 0, -0.566 - 0.325);
    ASSERT_FALSE(ret);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
