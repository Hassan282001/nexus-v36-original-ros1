#include <gtest/gtest.h>
#include <vector>
#include "enDat21_encoder.h"
#include "conversion_helper.h"
#include "enDat21_encoder_constants.h"
#include <ros/ros.h>

double epsilon = 1e-10;

TEST(countToRadTest, AssertionTest)
{

    double home = 10000;
    EnDat21_EncoderValue encoder = EnDat21_EncoderValue(home, 1);

    int32_t val = 10000 + int32_t(COUNTS_PER_REV / 4);
    double dval = static_cast<double>(val);

    encoder.countToRad(dval);

    EXPECT_NEAR(dval, (PI_2 / 4), epsilon);

    val = 10000 - int32_t(COUNTS_PER_REV / 4);

    standardize_count(val);
    dval = static_cast<double>(val);
    encoder.countToRad(dval);

    EXPECT_NEAR(dval, -(PI_2 / 4), epsilon);

    home = 10000;
    encoder = EnDat21_EncoderValue(home, 1, false);

    val = 10000 + int32_t(COUNTS_PER_REV / 4);
    dval = static_cast<double>(val);

    encoder.countToRad(dval);

    EXPECT_NEAR(dval, -(PI_2 / 4), epsilon);

    val = 10000 - int32_t(COUNTS_PER_REV / 4);

    standardize_count(val);
    dval = static_cast<double>(val);
    encoder.countToRad(dval);

    EXPECT_NEAR(dval, (PI_2 / 4), epsilon);
}

TEST(SingleRevolutionTest, AssertionTest)
{

    double home = 10000;
    EnDat21_EncoderValue encoder = EnDat21_EncoderValue(home, 1);

    double val = PI_2;
    encoder.absoluteRadToCount(val);

    int32_t counts = COUNTS_PER_REV + 10000;
    standardize_count(counts);
    EXPECT_NEAR(val, counts, epsilon);

    double home2 = 0;
    encoder = EnDat21_EncoderValue(home2, 1);

    double val2 = -PI_2;
    encoder.absoluteRadToCount(val2);

    counts = -COUNTS_PER_REV;
    standardize_count(counts);
    double exp = double(counts);

    EXPECT_NEAR(val2, exp, epsilon);

    home = 10000;
    encoder = EnDat21_EncoderValue(home, 1, false);

    val = PI_2;
    encoder.absoluteRadToCount(val);

    counts = 10000 - COUNTS_PER_REV;
    standardize_count(counts);
    EXPECT_NEAR(val, counts, epsilon);

    home2 = 0;
    encoder = EnDat21_EncoderValue(home2, 1, false);

    val2 = -PI_2;
    encoder.absoluteRadToCount(val2);

    counts = COUNTS_PER_REV;
    standardize_count(counts);
    exp = double(counts);

    EXPECT_NEAR(val2, exp, epsilon);
}

TEST(HalfRevolutionTest, AssertionTest)
{

    double home = 10000;
    EnDat21_EncoderValue encoder = EnDat21_EncoderValue(home, 1);

    double val = PI;
    encoder.absoluteRadToCount(val);

    int32_t counts = (COUNTS_PER_REV / 2) + 10000;
    standardize_count(counts);
    EXPECT_NEAR(val, counts, epsilon);

    double home2 = 0;
    encoder = EnDat21_EncoderValue(home2, 1);

    double val2 = -1 * PI;
    encoder.absoluteRadToCount(val2);

    counts = -(COUNTS_PER_REV / 2);
    standardize_count(counts);
    double exp = double(counts);

    EXPECT_NEAR(val2, exp, epsilon);

    ////
    home2 = 0;
    encoder = EnDat21_EncoderValue(home2, 1, false);

    val2 = -1 * PI;
    encoder.absoluteRadToCount(val2);

    counts = (COUNTS_PER_REV / 2);
    standardize_count(counts);
    exp = double(counts);

    EXPECT_NEAR(val2, exp, epsilon);
}

TEST(VelocityTest, AssertionTest)
{

    double home = 10000;
    EnDat21_EncoderValue encoder = EnDat21_EncoderValue(home, 1);

    double val = PI / 2;
    encoder.absoluteRadToCount(val);

    EXPECT_NEAR(val, (POSITIONS_PER_ENC_REV / (REV_PER_ENC_REV * 4)) + 10000, epsilon);

    double home2 = 0;
    encoder = EnDat21_EncoderValue(home2, 1);

    double val2 = -1 * PI / 2;
    encoder.absoluteRadToCount(val2);

    int32_t counts = static_cast<int32_t>(-1 * POSITIONS_PER_ENC_REV / (REV_PER_ENC_REV * 4));
    standardize_count(counts);
    double exp = double(counts);

    EXPECT_NEAR(val2, exp, epsilon);
}

TEST(HalfRevolutionPolarityTest, AssertionTest)
{

    double home = 0;
    EnDat21_EncoderValue encoder = EnDat21_EncoderValue(home, 1, false);

    double val = PI_2;
    encoder.absoluteRadToCount(val);

    int32_t counts = -COUNTS_PER_REV;
    standardize_count(counts);

    EXPECT_NEAR(val, counts, epsilon);

    ////
    encoder = EnDat21_EncoderValue(home, 1, true);

    val = PI_2;
    encoder.absoluteRadToCount(val);

    counts = COUNTS_PER_REV;
    standardize_count(counts);

    EXPECT_NEAR(val, counts, epsilon);
}

int main(int argc, char **argv)
{
    //    ros::init(argc, argv, "encoder_test");
    //    ros::NodeHandle nh, pnh("~");

    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
