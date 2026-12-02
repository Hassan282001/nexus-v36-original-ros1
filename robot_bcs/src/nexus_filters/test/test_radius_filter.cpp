#include "radius_filter.h"
#include <gtest/gtest.h>
#include "random_utility.hpp"
#include <stdio.h> /* printf */
#include <math.h>  /* sqrt */

using namespace nexus_utility;

nexus_msgs::objectPoint getMeasurement(double x, double y, double z)
{
    nexus_msgs::objectPoint m;
    m.base.resize(3);
    m.base[0] = x;
    m.base[1] = y;
    m.base[2] = z;
    return m;
}

TEST(TestRadiusFilter, Test1)
{
    ros::NodeHandle nh, pnh("~");
    RadiusFilter rf(nh, pnh);
    rf.setRadius(0.1);

    nexus_msgs::objectPoints crops;
    nexus_msgs::objectPoints weeds;
    weeds.boxes.push_back(getMeasurement(0, 0, 0));
    weeds.boxes.push_back(getMeasurement(0, 0, 0));
    weeds.boxes.push_back(getMeasurement(0, 0, 0));
    weeds.boxes.push_back(getMeasurement(0, 0, 0));

    int N = weeds.boxes.size();

    rf.filter_nn(crops, weeds);

    ASSERT_EQ(weeds.boxes.size(), N);
    ASSERT_EQ(crops.boxes.size(), 0);
}

TEST(TestRadiusFilter, Test2)
{
    ros::NodeHandle nh, pnh("~");
    RadiusFilter rf(nh, pnh);

    nexus_msgs::objectPoints crops;
    nexus_msgs::objectPoints weeds;
    weeds.boxes.push_back(getMeasurement(0, 0, 0));
    crops.boxes.push_back(getMeasurement(0, 0, 0));

    int N = weeds.boxes.size();

    rf.setRadius(0.1);
    rf.filter_nn(crops, weeds);

    ASSERT_EQ(weeds.boxes.size(), 0);
}

TEST(TestRadiusFilter, Test3)
{
    ros::NodeHandle nh, pnh("~");
    RadiusFilter rf(nh, pnh);

    nexus_msgs::objectPoints crops;
    nexus_msgs::objectPoints weeds;
    weeds.boxes.push_back(getMeasurement(0, 0, 0));
    crops.boxes.push_back(getMeasurement(0.09, 0, 0));

    int N = weeds.boxes.size();

    rf.setRadius(0.1);
    rf.filter_nn(crops, weeds);

    ASSERT_EQ(weeds.boxes.size(), 0);
}

TEST(TestRadiusFilter, Test4)
{
    ros::NodeHandle nh, pnh("~");
    RadiusFilter rf(nh, pnh);

    nexus_msgs::objectPoints crops;
    nexus_msgs::objectPoints weeds;
    weeds.boxes.push_back(getMeasurement(0, 0, 0));
    crops.boxes.push_back(getMeasurement(0.11, 0, 0));

    int N = weeds.boxes.size();

    rf.setRadius(0.1);
    rf.filter_nn(crops, weeds);

    ASSERT_EQ(weeds.boxes.size(), 1);
}

TEST(TestRadiusFilter, Test5)
{
    ros::NodeHandle nh, pnh("~");
    RadiusFilter rf(nh, pnh);

    nexus_msgs::objectPoints crops;
    nexus_msgs::objectPoints weeds;
    weeds.boxes.push_back(getMeasurement(0, 0, 0));
    weeds.boxes.push_back(getMeasurement(0.02, 0, 0));
    weeds.boxes.push_back(getMeasurement(0.005, 0, 0));
    crops.boxes.push_back(getMeasurement(0.11, 0, 0));

    int N = weeds.boxes.size();

    rf.setRadius(0.1);
    rf.filter_nn(crops, weeds);

    ASSERT_EQ(weeds.boxes.size(), 2);
    ASSERT_EQ(weeds.boxes[0].base[0], 0);
    ASSERT_EQ(weeds.boxes[1].base[0], 0.005);
}

double get_radius(nexus_msgs::objectPoint weed, nexus_msgs::objectPoint crop)
{
    double dx = (weed.base[0] - crop.base[0]);
    double dy = (weed.base[1] - crop.base[1]);
    return sqrt(pow(dx, 2) + pow(dy, 2));
}

double get_min_radius(nexus_msgs::objectPoint weed, nexus_msgs::objectPoints crops)
{
    double r = std::numeric_limits<double>::max();

    for (auto c : crops.boxes)
    {
        double rad = get_radius(weed, c);
        if (rad < r)
            r = rad;
    }

    return r;
}

void print_data(nexus_msgs::objectPoints weeds, nexus_msgs::objectPoints crops)
{
    std::cout << "weeds and radius" << '\n';
    for (auto i : weeds.boxes)
    {
        std::cout << i.base[0] << ' ' << i.base[1] << ' ' << get_min_radius(i, crops) << '\n';
    }
}

TEST(TestRadiusFilter, Test6)
{
    ros::NodeHandle nh, pnh("~");
    RadiusFilter rf(nh, pnh);

    nexus_msgs::objectPoints crops;
    nexus_msgs::objectPoints weeds;
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    weeds.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));

    crops.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    crops.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    crops.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));
    crops.boxes.push_back(getMeasurement(fRand(-0.2, 0.2), fRand(-0.2, 0.2), 0));

    int N = weeds.boxes.size();

    std::cout << "size in " << N << '\n';
    rf.setRadius(0.1);
    rf.filter_nn(crops, weeds);

    std::cout << "size out " << weeds.boxes.size() << '\n';
    print_data(weeds, crops);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_radius_filter");
    return RUN_ALL_TESTS();
}
