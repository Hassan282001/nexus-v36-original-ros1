#include <gtest/gtest.h>
#include <ros/ros.h>
#include "detections_sync.h"

void printmsg(std::vector<nexus_msgs::objectPoint> msg)
{
    for (auto i : msg)
    {
        std::cout << i.base[0] << ' ' << i.base[1] << ' ' << i.base[2] << '\n';
    }
}

TEST(VelocityProject, Test1)
{
    ros::NodeHandle nh, pnh("~");
    DetectionsSync ds(nh, pnh);

    nav_msgs::Odometry::Ptr o = boost::make_shared<nav_msgs::Odometry>();
    o->twist.twist.linear.x = 0.1;
    nav_msgs::Odometry::ConstPtr odom = o;

    double dt = 0;
    std::vector<nexus_msgs::objectPoint> msg;

    nexus_msgs::objectPoint pt;
    pt.base.resize(3);
    pt.base[0] = 0.5;
    pt.base[1] = 0.0;
    pt.base[2] = 0.0;
    msg.push_back(pt);
    std::vector<nexus_msgs::objectPoint> msg_before = msg;
    ds.projectVelocity(msg, odom, dt);

    ASSERT_EQ(msg[0].base[0], msg_before[0].base[0]);
    ASSERT_EQ(msg[0].base[1], msg_before[0].base[1]);
    ASSERT_EQ(msg[0].base[2], msg_before[0].base[2]);
}

TEST(VelocityProject, Test2)
{
    ros::NodeHandle nh, pnh("~");
    DetectionsSync ds(nh, pnh);

    nav_msgs::Odometry::Ptr o = boost::make_shared<nav_msgs::Odometry>();
    o->twist.twist.linear.x = 0.1;
    nav_msgs::Odometry::ConstPtr odom = o;

    double dt = 0.1;
    std::vector<nexus_msgs::objectPoint> msg;

    nexus_msgs::objectPoint pt;
    pt.base.resize(3);
    pt.base[0] = 0.5;
    pt.base[1] = 0.0;
    pt.base[2] = 0.0;
    msg.push_back(pt);
    std::vector<nexus_msgs::objectPoint> msg_before = msg;
    ds.projectVelocity(msg, odom, dt);

    printmsg(msg);

    ASSERT_LT(msg[0].base[0], msg_before[0].base[0]);
    ASSERT_EQ(msg[0].base[1], msg_before[0].base[1]);
    ASSERT_EQ(msg[0].base[2], msg_before[0].base[2]);
}

TEST(VelocityProject, Test3)
{
    ros::NodeHandle nh, pnh("~");
    DetectionsSync ds(nh, pnh);

    nav_msgs::Odometry::Ptr o = boost::make_shared<nav_msgs::Odometry>();
    o->twist.twist.linear.x = 0.1;
    nav_msgs::Odometry::ConstPtr odom = o;

    double dt = -0.1;
    std::vector<nexus_msgs::objectPoint> msg;

    nexus_msgs::objectPoint pt;
    pt.base.resize(3);
    pt.base[0] = 0.5;
    pt.base[1] = 0.0;
    pt.base[2] = 0.0;
    msg.push_back(pt);
    std::vector<nexus_msgs::objectPoint> msg_before = msg;
    ds.projectVelocity(msg, odom, dt);

    printmsg(msg);

    ASSERT_GT(msg[0].base[0], msg_before[0].base[0]);
    ASSERT_EQ(msg[0].base[1], msg_before[0].base[1]);
    ASSERT_EQ(msg[0].base[2], msg_before[0].base[2]);
}

TEST(VelocityProject, Test4)
{
    ros::NodeHandle nh, pnh("~");
    DetectionsSync ds(nh, pnh);

    nav_msgs::Odometry::Ptr o = boost::make_shared<nav_msgs::Odometry>();
    o->twist.twist.angular.z = 0.1;
    nav_msgs::Odometry::ConstPtr odom = o;

    double dt = 0.1;
    std::vector<nexus_msgs::objectPoint> msg;

    nexus_msgs::objectPoint pt;
    pt.base.resize(3);
    pt.base[0] = 0.5;
    pt.base[1] = 0.0;
    pt.base[2] = 0.0;
    msg.push_back(pt);
    std::vector<nexus_msgs::objectPoint> msg_before = msg;
    ds.projectVelocity(msg, odom, dt);

    printmsg(msg);
    ASSERT_LT(msg[0].base[0], msg_before[0].base[0]);
    ASSERT_LT(msg[0].base[1], msg_before[0].base[1]);
    ASSERT_EQ(msg[0].base[2], msg_before[0].base[2]);
}

TEST(VelocityProject, Test5)
{
    ros::NodeHandle nh, pnh("~");
    DetectionsSync ds(nh, pnh);

    nav_msgs::Odometry::Ptr o = boost::make_shared<nav_msgs::Odometry>();
    o->twist.twist.angular.z = 0.1;
    nav_msgs::Odometry::ConstPtr odom = o;

    double dt = -0.1;
    std::vector<nexus_msgs::objectPoint> msg;

    nexus_msgs::objectPoint pt;
    pt.base.resize(3);
    pt.base[0] = 0.5;
    pt.base[1] = 0.0;
    pt.base[2] = 0.0;
    msg.push_back(pt);
    std::vector<nexus_msgs::objectPoint> msg_before = msg;
    ds.projectVelocity(msg, odom, dt);

    printmsg(msg);
    ASSERT_LT(msg[0].base[0], msg_before[0].base[0]);
    ASSERT_GT(msg[0].base[1], msg_before[0].base[1]);
    ASSERT_EQ(msg[0].base[2], msg_before[0].base[2]);
}

TEST(VelocityProject, Test6)
{
    ros::NodeHandle nh, pnh("~");
    DetectionsSync ds(nh, pnh);

    nav_msgs::Odometry::Ptr o = boost::make_shared<nav_msgs::Odometry>();
    o->twist.twist.linear.y = 0.1;
    nav_msgs::Odometry::ConstPtr odom = o;

    double dt = 0.1;
    std::vector<nexus_msgs::objectPoint> msg;

    nexus_msgs::objectPoint pt;
    pt.base.resize(3);
    pt.base[0] = 0.5;
    pt.base[1] = 0.0;
    pt.base[2] = 0.0;
    msg.push_back(pt);
    std::vector<nexus_msgs::objectPoint> msg_before = msg;
    ds.projectVelocity(msg, odom, dt);

    printmsg(msg);
    ASSERT_EQ(msg[0].base[0], msg_before[0].base[0]);
    ASSERT_LT(msg[0].base[1], msg_before[0].base[1]);
    ASSERT_EQ(msg[0].base[2], msg_before[0].base[2]);
}

TEST(VelocityProject, Test7)
{
    ros::NodeHandle nh, pnh("~");
    DetectionsSync ds(nh, pnh);

    nav_msgs::Odometry::Ptr o = boost::make_shared<nav_msgs::Odometry>();
    o->twist.twist.linear.y = 0.1;
    nav_msgs::Odometry::ConstPtr odom = o;

    double dt = -0.1;
    std::vector<nexus_msgs::objectPoint> msg;

    nexus_msgs::objectPoint pt;
    pt.base.resize(3);
    pt.base[0] = 0.5;
    pt.base[1] = 0.0;
    pt.base[2] = 0.0;
    msg.push_back(pt);
    std::vector<nexus_msgs::objectPoint> msg_before = msg;
    ds.projectVelocity(msg, odom, dt);

    printmsg(msg);
    ASSERT_EQ(msg[0].base[0], msg_before[0].base[0]);
    ASSERT_GT(msg[0].base[1], msg_before[0].base[1]);
    ASSERT_EQ(msg[0].base[2], msg_before[0].base[2]);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_detections_node_velocity_project");
    return RUN_ALL_TESTS();
}