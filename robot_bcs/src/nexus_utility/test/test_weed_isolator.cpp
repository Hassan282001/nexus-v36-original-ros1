#include "weed_isolator.h"
#include <gtest/gtest.h>

nexus_msgs::objectPoints getPoints(std::vector<std::vector<double>> pts)
{
    static int id = 0;

    nexus_msgs::objectPoints points;

    for (size_t i = 0; i < pts.size(); i++)
    {
        nexus_msgs::objectPoint pt;
        pt.base.resize(3);
        pt.base[0] = pts[i][0];
        pt.base[1] = pts[i][1];
        pt.base[2] = pts[i][2];
        pt.ids.push_back(id);
        points.boxes.push_back(pt);
        id++;
    }

    return points;
}

TEST(WeedIsolatorTest, Test1)
{
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    WeedIsolator wi(nh, pnh);

    nexus_msgs::objectPoints weed_points = getPoints({{0.1, 0.1, 0}});
    nexus_msgs::objectPoints crop_points = getPoints({{0.1, 0.1, 0}});

    wi.m_radius = 0.1;
    wi.filterNeighbors(weed_points, crop_points);

    ASSERT_EQ(weed_points.boxes.size(), 1);
}

TEST(WeedIsolatorTest, Test2)
{
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    WeedIsolator wi(nh, pnh);

    nexus_msgs::objectPoints weed_points = getPoints({{0.2, 0.1, 0}});
    nexus_msgs::objectPoints crop_points = getPoints({{0.1, 0.1, 0}});

    wi.m_radius = 0.1;
    wi.filterNeighbors(weed_points, crop_points);

    ASSERT_EQ(weed_points.boxes.size(), 0);
}

TEST(WeedIsolatorTest, Test3)
{
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    WeedIsolator wi(nh, pnh);

    nexus_msgs::objectPoints weed_points = getPoints({{0.2, 0.1, 0}});
    nexus_msgs::objectPoints crop_points = getPoints({{0.1, 0.1, 0}, {0.15, 0.1, 0}});

    wi.m_radius = 0.1;
    wi.filterNeighbors(weed_points, crop_points);

    ASSERT_EQ(weed_points.boxes.size(), 1);
}

TEST(WeedIsolatorTest, Test4)
{
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    WeedIsolator wi(nh, pnh);

    nexus_msgs::objectPoints weed_points = getPoints({{0.2, 0.1, 0}});
    nexus_msgs::objectPoints crop_points;

    wi.m_radius = 0.1;
    wi.filterNeighbors(weed_points, crop_points);

    ASSERT_EQ(weed_points.boxes.size(), 0);
}

TEST(WeedIsolatorTest, Test5)
{
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    WeedIsolator wi(nh, pnh);

    nexus_msgs::objectPoints weed_points = getPoints({{0, 0, 0}, {0.1, 0, 0}, {0.2, 0, 0}, {0.15, 0, 0}});
    nexus_msgs::objectPoints crop_points = getPoints({{0.15, 0.0, 0}});

    wi.m_radius = 0.1;
    wi.filterNeighbors(weed_points, crop_points);

    ASSERT_EQ(weed_points.boxes.size(), 3);
    ASSERT_EQ(weed_points.boxes[0].base[0], 0.1);
    ASSERT_EQ(weed_points.boxes[1].base[0], 0.2);
    ASSERT_EQ(weed_points.boxes[2].base[0], 0.15);
}

TEST(WeedIsolatorTest, Test6)
{
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    WeedIsolator wi(nh, pnh);

    nexus_msgs::objectPoints weed_points = getPoints({{0, 0, 0}, {0.1, 0, 0}, {0.2, 0, 0}, {0.15, 0, 0}});
    nexus_msgs::objectPoints crop_points = getPoints({{0.15, 0.0, 0}});

    wi.m_radius = 0.2;
    wi.filterNeighbors(weed_points, crop_points);

    ASSERT_EQ(weed_points.boxes.size(), 4);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_weed_isolator");
    return RUN_ALL_TESTS();
}