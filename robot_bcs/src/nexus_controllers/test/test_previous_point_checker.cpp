
#include <ros/ros.h>
#include <gtest/gtest.h>
#include <iostream>
#include "previous_point_checker.h"
#include "nexus_msgs/objectPoint.h"
#include "nexus_msgs/objectPoints.h"
#include "helper.h"

nexus_msgs::objectPoints::Ptr getPoints(std::vector<uint32_t> ids)
{
    nexus_msgs::objectPoints::Ptr points = boost::make_shared<nexus_msgs::objectPoints>();

    for (auto i : ids)
    {
        nexus_msgs::objectPoint pt;
        pt.id = i;
        points->boxes.push_back(pt);
    }

    return points;
}

uint32_t getPointById(uint32_t id)
{
    uint32_t pt;
    pt = id;
    return pt;
}

void showOutput(std::vector<std::vector<uint32_t>> output)
{
    std::cout << "output" << '\n';
    for (const auto i : output)
    {
        for (const auto j : i)
            std::cout << j << '\n';
    }
}

uint32_t pt0 = getPointById(0);
uint32_t pt1 = getPointById(1);
uint32_t pt2 = getPointById(2);
uint32_t pt3 = getPointById(3);
uint32_t pt4 = getPointById(4);
uint32_t pt5 = getPointById(5);
uint32_t pt6 = getPointById(6);
uint32_t pt7 = getPointById(7);

TEST(PreviousPointCheckerTests, SimpleInsert)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    ppc.addVisitedPoint(pt0);

    ASSERT_EQ(ppc.m_posted_landmarks.size(), 1);
    ASSERT_EQ(ppc.m_posted_landmarks[0], 0);
}

TEST(PreviousPointCheckerTests, SimpleInsertRemove1)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    ppc.addVisitedPoint(pt0);

    ppc.removeVisitedPoint(pt0);

    ASSERT_EQ(ppc.m_posted_landmarks.size(), 0);
}

TEST(PreviousPointCheckerTests, SimpleInsertRemove2)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    ppc.addVisitedPoint(pt0);

    ppc.removeVisitedPoint(pt1);

    ASSERT_EQ(ppc.m_posted_landmarks.size(), 1);
}

TEST(PreviousPointCheckerTests, SimpleInsertRemove3)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    ppc.addVisitedPoint(pt0);
    ppc.addVisitedPoint(pt1);

    ppc.removeVisitedPoint(pt1);

    ASSERT_EQ(ppc.m_posted_landmarks.size(), 1);
    ASSERT_EQ(ppc.m_posted_landmarks[0], 0);
}

TEST(PreviousPointCheckerTests, SortedInsertion)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    std::vector<uint32_t> myvector;

    // set some values:
    for (int i = 0; i < 8; ++i)
        myvector.push_back(i); // 0 1 2 3 4 5 6 7

    // using built-in random generator:
    std::random_shuffle(myvector.begin(), myvector.end());
    for (size_t i = 0; i < myvector.size(); ++i)
    {
        ppc.addVisitedPoint(getPointById(myvector[i]));
    }

    ASSERT_EQ(ppc.m_posted_landmarks.size(), myvector.size());
    for (int i = 0; i < ppc.m_posted_landmarks.size(); i++)
    {
        ASSERT_EQ(ppc.m_posted_landmarks[i], i);
    }
}

TEST(PreviousPointCheckerTests, Removal)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    std::vector<uint32_t> myvector;

    // set some values:
    for (int i = 0; i < 8; ++i)
        myvector.push_back(i); // 0 1 2 3 4 5 6 7

    // using built-in random generator:
    std::random_shuffle(myvector.begin(), myvector.end());
    for (size_t i = 0; i < myvector.size(); ++i)
    {
        ppc.addVisitedPoint(getPointById(myvector[i]));
    }

    ppc.removeVisitedPoint(getPointById(1));

    ASSERT_EQ(ppc.m_posted_landmarks.size(), myvector.size() - 1);
    ASSERT_EQ(ppc.m_posted_landmarks[0], 0);
    ASSERT_EQ(ppc.m_posted_landmarks[1], 2);
    ASSERT_EQ(ppc.m_posted_landmarks[2], 3);
    ASSERT_EQ(ppc.m_posted_landmarks[3], 4);
    ASSERT_EQ(ppc.m_posted_landmarks[4], 5);
    ASSERT_EQ(ppc.m_posted_landmarks[5], 6);
    ASSERT_EQ(ppc.m_posted_landmarks[6], 7);
}

TEST(PreviousPointCheckerTests, Filter)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    std::vector<uint32_t> myvector;

    // set some values:
    for (int i = 0; i < 8; ++i)
        myvector.push_back(i); // 0 1 2 3 4 5 6 7

    // using built-in random generator:
    std::random_shuffle(myvector.begin(), myvector.end());
    for (size_t i = 0; i < myvector.size(); ++i)
    {
        ppc.addVisitedPoint(getPointById(myvector[i]));
    }

    std::vector<uint32_t> myvector_input;
    for (int i = 4; i < 12; ++i)
        myvector_input.push_back(getPointById(i)); // 4 5 6 7 8 9 10 11

    std::vector<uint32_t> output;
    ppc.filterPoints(myvector_input, output);

    ASSERT_EQ(output.size(), 4);
    ASSERT_EQ(output[0], 8);
    ASSERT_EQ(output[1], 9);
    ASSERT_EQ(output[2], 10);
    ASSERT_EQ(output[3], 11);
}

TEST(PreviousPointCheckerTests, FilterNothing)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    std::vector<uint32_t> myvector;

    // set some values:
    for (int i = 0; i < 8; ++i)
        myvector.push_back(i); // 0 1 2 3 4 5 6 7

    // using built-in random generator:
    std::random_shuffle(myvector.begin(), myvector.end());
    for (size_t i = 0; i < myvector.size(); ++i)
    {
        ppc.addVisitedPoint(getPointById(myvector[i]));
    }

    std::vector<uint32_t> myvector_input;
    std::vector<uint32_t> output;
    ppc.filterPoints(myvector_input, output);

    ASSERT_EQ(output.size(), 0);
}

TEST(PreviousPointCheckerTests, FiltereWithCheckerTest)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    nexus_msgs::objectPoints::Ptr measurements = getPoints({0, 1, 2});

    ppc.filterWithChecker(*measurements);

    ASSERT_EQ(measurements->boxes.size(), 3);
}

TEST(PreviousPointCheckerTests, FiltereWithCheckerTest2)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    nexus_msgs::objectPoints::Ptr measurements = getPoints({0, 1, 2});
    ASSERT_EQ(measurements->boxes.size(), 3);

    ppc.addVisitedPoint(1);

    ppc.filterWithChecker(*measurements);

    ASSERT_EQ(measurements->boxes.size(), 2);
    ASSERT_EQ(measurements->boxes[0].id, 0);
    ASSERT_EQ(measurements->boxes[1].id, 2);
}

TEST(PreviousPointCheckerTests, RemoveTwice)
{
    PreviousPointChecker ppc = PreviousPointChecker();

    ppc.addVisitedPoint(1);
    ppc.addVisitedPoint(1);
    ppc.addVisitedPoint(1);

    ppc.removeVisitedPoint(1);
    ppc.removeVisitedPoint(1);
    ppc.removeVisitedPoint(1);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_previous_point_checker");
    return RUN_ALL_TESTS();
}
