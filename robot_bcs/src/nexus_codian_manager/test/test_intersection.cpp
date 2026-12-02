#include "kinematics.hpp"
#include "vec_types/vec.h"
#include <math.h>
#include <gtest/gtest.h>
using namespace codian_td4_kinematics;

TEST(Intersection, test1)
{
    std::pair<double, double> p1 = std::make_pair(0, 0);
    std::pair<double, double> p2 = std::make_pair(1, 0);
    std::pair<double, double> p3 = std::make_pair(0.5, 1);
    std::pair<double, double> p4 = std::make_pair(0.5, -1);

    bool ret = doIntersect(p1, p2, p3, p4);
    ASSERT_TRUE(ret);
}

TEST(Intersection, test2)
{
    std::pair<double, double> p1 = std::make_pair(0, 0);
    std::pair<double, double> p2 = std::make_pair(1, 0);
    std::pair<double, double> p3 = std::make_pair(-0.5, 1);
    std::pair<double, double> p4 = std::make_pair(-0.5, -1);

    bool ret = doIntersect(p1, p2, p3, p4);
    ASSERT_FALSE(ret);
}

TEST(Intersection, test5)
{
    std::pair<double, double> p1 = std::make_pair(0.25, 0.0);
    std::pair<double, double> p2 = std::make_pair(0.0, 0.0);
    std::pair<double, double> p3 = std::make_pair(0.2, 1.0);

    std::pair<double, double> p4;
    for (size_t i = 0; i < 20; i++)
    {
        double s = 0.0 + i * 0.01;
        p4 = std::make_pair(s, -1.0);

        bool ret = doIntersect(p1, p2, p3, p4);

        ASSERT_TRUE(ret);
    }
}

TEST(Intersection, test6)
{
    std::pair<double, double> p1 = std::make_pair(0.25, 0.0);
    std::pair<double, double> p2 = std::make_pair(0.0, 0.0);

    std::pair<double, double> p3 = std::make_pair(0.0, -1.0);
    std::pair<double, double> p4 = std::make_pair(0.0, -2.0);
    bool ret = doIntersect(p1, p2, p3, p4);

    ASSERT_FALSE(ret);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}