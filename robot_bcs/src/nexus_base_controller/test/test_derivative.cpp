#include <gtest/gtest.h>
#include "derivative.h"

TEST(DerivativeTest, nan)
{

    DerivativeCompute dc;

    double now = ros::Time::now().toSec();
    double error = 1.0;
    const double derivative = dc.computeDerivative(error, now);
    ASSERT_EQ(std::isnan(derivative), true);
}

TEST(DerivativeTest, nan_time)
{

    DerivativeCompute dc;

    double now = ros::Time::now().toSec();
    double error = 1.0;
    dc.computeDerivative(error, now);

    double now2 = now + 0.499;
    const double derivative = dc.computeDerivative(error, now2);

    ASSERT_EQ(std::isnan(derivative), true);
}

TEST(DerivativeTest, zero_derivative)
{

    DerivativeCompute dc;

    double now = ros::Time::now().toSec();
    double error = 1.0;
    dc.computeDerivative(error, now);

    double now2 = now + 0.501;
    const double derivative = dc.computeDerivative(error, now2);

    ASSERT_EQ(derivative, 0);
}
/*
TEST(DerivativeTest, positive_derivative)
{

    DerivativeCompute dc;

    double now = ros::Time::now().toSec();
    double error = 1.0;
    dc.computeDerivative(error, now);

    double now2 = now + 0.5;
    double error2 = 2.0;
    const double derivative = dc.computeDerivative(error2, now2);

    ASSERT_EQ(derivative, 2);

}


TEST(DerivativeTest, negative_derivative)
{

    DerivativeCompute dc;

    double now = ros::Time::now().toSec();
    double error = 1.0;
    dc.computeDerivative(error, now);

    double now2 = now + 0.5;
    double error2 = 0.0;
    const double derivative = dc.computeDerivative(error2, now2);

    ASSERT_EQ(derivative, -2);

}
*/
int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "forward_inverse_test");
    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}
