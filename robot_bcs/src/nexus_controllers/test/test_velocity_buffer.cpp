#include <ros/ros.h>
#include <gtest/gtest.h>
#include <iostream>
#include "velocity_buffer.h"

nav_msgs::Odometry getOdomMsg(
    double linx,
    double liny,
    double linz,
    double angx,
    double angy,
    double angz,
    ros::Time time)
{
    nav_msgs::Odometry msg;
    msg.twist.twist.linear.x = linx;
    msg.twist.twist.linear.y = liny;
    msg.twist.twist.linear.z = linz;
    msg.twist.twist.angular.x = angx;
    msg.twist.twist.angular.y = angy;
    msg.twist.twist.angular.z = angz;
    msg.header.stamp = time;
    return msg;
}

TEST(VelocityBuffer, EmptyBufferTest)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    bool ret = vb.queryVelocity(0);
    ASSERT_FALSE(ret);
}

TEST(VelocityBuffer, OnlyOneBufferTest)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    ros::Time now = ros::Time::now();
    ros::Time past = now - ros::Duration(1);
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now));

    bool ret = vb.queryVelocity(past.toSec());

    ASSERT_FALSE(ret);
}

TEST(VelocityBuffer, PastQueryTest)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    vb.setBufferTimeSize(5);
    ros::Time now = ros::Time::now();
    ros::Time past = now - ros::Duration(1);

    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(1)));
    bool ret = vb.queryVelocity(past.toSec());

    ASSERT_FALSE(ret);
}

TEST(VelocityBuffer, FutureQueryTest)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    vb.setBufferTimeSize(5);
    ros::Time now = ros::Time::now();
    ros::Time past = now + ros::Duration(2);

    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(1)));
    bool ret = vb.queryVelocity(past.toSec());

    ASSERT_FALSE(ret);
}

TEST(VelocityBuffer, InsertionTest)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    vb.setBufferTimeSize(2);
    ros::Time now = ros::Time::now();

    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(1)));

    ASSERT_EQ(vb.accessVelocityBuffer().size(), 2);

    ASSERT_EQ(vb.accessVelocityBuffer().front().header.stamp, now);
    ASSERT_EQ(vb.accessVelocityBuffer().back().header.stamp, now + ros::Duration(1));

    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(3)));

    ASSERT_EQ(vb.accessVelocityBuffer().size(), 2);
    ASSERT_EQ(vb.accessVelocityBuffer().front().header.stamp, now + ros::Duration(1));
    ASSERT_EQ(vb.accessVelocityBuffer().back().header.stamp, now + ros::Duration(3));
}

TEST(VelocityBuffer, AverageTest1)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    vb.setBufferTimeSize(5);
    ros::Time now = ros::Time::now();

    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now));
    vb.pushVelocity(getOdomMsg(1, 0, 0, 0, 0, 0, now + ros::Duration(1)));

    vb.queryVelocity((now + ros::Duration(1)).toSec());

    ASSERT_EQ(vb.getLinX(), 1);
}

TEST(VelocityBuffer, AverageTest2)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    vb.setBufferTimeSize(5);
    ros::Time now = ros::Time::now();

    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now));
    vb.pushVelocity(getOdomMsg(1, 0, 0, 0, 0, 0, now + ros::Duration(1)));

    vb.queryVelocity((now).toSec());

    ASSERT_EQ(vb.getLinX(), 0);
}

TEST(VelocityBuffer, AverageTest3)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    vb.setBufferTimeSize(5);
    ros::Time now = ros::Time::now();

    vb.pushVelocity(getOdomMsg(13413538, 0, 0, 0, 0, 0, now));
    vb.pushVelocity(getOdomMsg(1000123, 0, 0, 0, 0, 0, now + ros::Duration(1)));
    vb.pushVelocity(getOdomMsg(1, 0, 0, 0, 0, 0, now + ros::Duration(1.02)));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(1.04)));

    vb.queryVelocity((now + ros::Duration(1.03)).toSec());

    ASSERT_EQ(vb.getLinX(), 0.5);
}

TEST(VelocityBuffer, AverageTest4)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    vb.setBufferTimeSize(5);
    ros::Time now = ros::Time::now();

    vb.pushVelocity(getOdomMsg(13413538, 0, 0, 0, 0, 0, now));
    vb.pushVelocity(getOdomMsg(1000123, 0, 0, 0, 0, 0, now + ros::Duration(1)));
    vb.pushVelocity(getOdomMsg(1, 0, 0, 0, 0, 0, now + ros::Duration(1.02)));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(1.04)));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(1.05)));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(1.06)));

    vb.queryVelocity((now + ros::Duration(1.03)).toSec());

    ASSERT_EQ(vb.getLinX(), (0.5 * 1 + 0 + 0 + 0) / (0.5 + 0.5 + 1 + 1));
}

TEST(VelocityBuffer, AverageTest5)
{
    ros::NodeHandle nh, pnh("~");
    VelocityBuffer vb = VelocityBuffer(nh, pnh);

    vb.setBufferTimeSize(10);
    ros::Time now = ros::Time::now();

    vb.pushVelocity(getOdomMsg(13413538, 0, 0, 0, 0, 0, now));
    vb.pushVelocity(getOdomMsg(1000123, 0, 0, 0, 0, 0, now + ros::Duration(1)));
    vb.pushVelocity(getOdomMsg(1, 0, 0, 0, 0, 0, now + ros::Duration(2)));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(3)));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(4)));
    vb.pushVelocity(getOdomMsg(0, 0, 0, 0, 0, 0, now + ros::Duration(5)));

    vb.queryVelocity((now + ros::Duration(2.75)).toSec());

    ASSERT_EQ(vb.getLinX(), (0.25 * 1 + 0 + 0 + 0) / (0.25 + 0.75 + 1 + 1));
}
int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_velocity_buffer");
    return RUN_ALL_TESTS();
}