#include <ros/ros.h>
#include <gtest/gtest.h>
#include <iostream>
#include <geometry_msgs/TransformStamped.h>
#include <cstdio>
#include <tf2/LinearMath/Quaternion.h>
#include <tf/transform_broadcaster.h>
#include <mutex>

#include <thread>
#include <broadcaster.hpp>
#include <weed_assigner.h>

void setTransform(double x, double y, double z, double roll, double pitch, double yaw, const ros::Time &time, std::string from, std::string to)
{
    tf::Transform t;
    t.setOrigin(tf::Vector3(x, y, z));
    tf::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    t.setRotation(q);
    TFBroadcaster::instance()->addTransform(tf::StampedTransform(t, time, from, to));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    tf::TransformListener listener;
    double elapsed = 0.0;

    ros::Time start = ros::Time::now();
    tf::StampedTransform transform;
    while (elapsed < 5)
    {
        elapsed = ros::Time::now().toSec() - start.toSec();

        listener.waitForTransform(from, to,
                                  ros::Time(0), ros::Duration(30));
        listener.lookupTransform(from, to,
                                 ros::Time(0), transform);

        if ((transform.getOrigin().getX() == x) && (transform.getOrigin().getY() == y) && (transform.getOrigin().getZ() == z) && (transform.getBasis()[0][0] == t.getBasis()[0][0]) && (transform.getBasis()[1][0] == t.getBasis()[1][0]) && (transform.getBasis()[2][0] == t.getBasis()[2][0]) && (transform.getBasis()[0][1] == t.getBasis()[0][1]) && (transform.getBasis()[1][1] == t.getBasis()[1][1]) && (transform.getBasis()[2][1] == t.getBasis()[2][1]) && (transform.getBasis()[0][2] == t.getBasis()[0][2]) && (transform.getBasis()[1][2] == t.getBasis()[1][2]) && (transform.getBasis()[2][2] == t.getBasis()[2][2]))
        {
            break;
        }
    }

    ASSERT_EQ(transform.getOrigin().getX(), x);
    ASSERT_EQ(transform.getOrigin().getY(), y);
    ASSERT_EQ(transform.getOrigin().getZ(), z);

    ASSERT_EQ(transform.getBasis()[0][0], t.getBasis()[0][0]);
    ASSERT_EQ(transform.getBasis()[1][0], t.getBasis()[1][0]);
    ASSERT_EQ(transform.getBasis()[2][0], t.getBasis()[2][0]);
    ASSERT_EQ(transform.getBasis()[0][1], t.getBasis()[0][1]);
    ASSERT_EQ(transform.getBasis()[1][1], t.getBasis()[1][1]);
    ASSERT_EQ(transform.getBasis()[2][1], t.getBasis()[2][1]);
    ASSERT_EQ(transform.getBasis()[0][2], t.getBasis()[0][2]);
    ASSERT_EQ(transform.getBasis()[1][2], t.getBasis()[1][2]);
    ASSERT_EQ(transform.getBasis()[2][2], t.getBasis()[2][2]);
}

/*

-> simple test (3 landmarks / upcoming for each)
-> simple test (3 landmarks / working area for each)

-> simple test (3 landmarks / upcoming for one) x3

-> no overlap test

-> oveerlap test simple test (4 landmarks) -> one for each, one overlapping, and one for left, assert overlapping is left

*/

std::string left_delta_name = "left_delta";
std::string mid_delta_name = "mid_delta";
std::string right_delta_name = "right_delta";

std::shared_ptr<WeedAssigner> initialize(bool left, bool mid, bool right, tf::StampedTransform left_tf, tf::StampedTransform mid_tf, tf::StampedTransform right_tf)
{

    ros::Time time = ros::Time(0);
    double roll, pitch, yaw;

    left_tf.getBasis().getRPY(roll, pitch, yaw);
    setTransform(left_tf.getOrigin().getX(), left_tf.getOrigin().getY(), left_tf.getOrigin().getZ(), roll, pitch, yaw, time, "base_footprint", left_delta_name);

    mid_tf.getBasis().getRPY(roll, pitch, yaw);
    setTransform(mid_tf.getOrigin().getX(), mid_tf.getOrigin().getY(), mid_tf.getOrigin().getZ(), roll, pitch, yaw, time, "base_footprint", mid_delta_name);

    right_tf.getBasis().getRPY(roll, pitch, yaw);
    setTransform(right_tf.getOrigin().getX(), right_tf.getOrigin().getY(), right_tf.getOrigin().getZ(), roll, pitch, yaw, time, "base_footprint", right_delta_name);

    ros::NodeHandle nh, pnh("~");

    pnh.setParam("using_delta_left", left);
    pnh.setParam("using_delta_mid", mid);
    pnh.setParam("using_delta_right", right);

    pnh.setParam("delta_left_frame_name", left_delta_name);
    pnh.setParam("delta_mid_frame_name", mid_delta_name);
    pnh.setParam("delta_right_frame_name", right_delta_name);

    pnh.setParam("left_delta_gripper_frame", "left_delta_gripper_frame");
    pnh.setParam("mid_delta_gripper_frame", "mid_delta_gripper_frame");
    pnh.setParam("right_delta_gripper_frame", "right_delta_gripper_frame");

    pnh.setParam("left_delta_ee_name", "left_delta_ee_name");
    pnh.setParam("mid_delta_ee_name", "mid_delta_ee_name");
    pnh.setParam("right_delta_ee_name", "right_delta_ee_name");

    setTransform(0, 0, 0, 0, 0, 0, time, "left_delta_ee_name", "left_delta_gripper_frame");
    setTransform(0, 0, 0, 0, 0, 0, time, "mid_delta_ee_name", "mid_delta_gripper_frame");
    setTransform(0, 0, 0, 0, 0, 0, time, "right_delta_ee_name", "right_delta_gripper_frame");

    std::shared_ptr<WeedAssigner> wa = std::make_shared<WeedAssigner>(nh, pnh);

    return wa;
}

nexus_msgs::objectPoints::Ptr getPoints(std::vector<std::vector<double>> pts)
{
    nexus_msgs::objectPoints::Ptr points = boost::make_shared<nexus_msgs::objectPoints>();

    for (auto i : pts)
    {
        nexus_msgs::objectPoint pt;
        pt.base.resize(3);
        pt.base[0] = i[0];
        pt.base[1] = i[1];
        pt.base[2] = i[2];
        pt.class_name = 2;
        points->boxes.push_back(pt);
    }

    return points;
}

void printAssignments(std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments)
{
    for (auto i : weed_assignments)
    {
        switch (i)
        {

        case WeedAssigner::DELTA_SELECTION::LEFT:
            std::cout << "LEFT" << '\n';
            break;

        case WeedAssigner::DELTA_SELECTION::MID:
            std::cout << "MID" << '\n';
            break;

        case WeedAssigner::DELTA_SELECTION::RIGHT:
            std::cout << "RIGHT" << '\n';
            break;

        case WeedAssigner::DELTA_SELECTION::NONE:
            std::cout << "NONE" << '\n';
            break;
        }
    }
}

/*
Upcoming left weed

TEST(WeedAssigner, Test1)
{
    tf::Transform t; t.setOrigin(tf::Vector3(0, 0, 0));
    tf::Quaternion q; q.setRPY(0, 0, 0); t.setRotation(q);

    std::shared_ptr<WeedAssigner> wa = initialize(true, false, false,
                tf::StampedTransform(t, ros::Time(0), "base_footprint", left_delta_name),
                tf::StampedTransform(t, ros::Time(0), "base_footprint", mid_delta_name),
                tf::StampedTransform(t, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{1,0,0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();
    printAssignments(weed_assignments);
    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());


}
*/
/*
InWA left weed
*/
TEST(WeedAssigner, Test1point5)
{
    tf::Transform t;
    t.setOrigin(tf::Vector3(0, 0, 0.7));
    tf::Quaternion q;
    q.setRPY(0, 0, 0);
    t.setRotation(q);

    std::shared_ptr<WeedAssigner> wa = initialize(true, false, false,
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{0, 0, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();
    printAssignments(weed_assignments);

    ASSERT_EQ(weed_assignments.size(), 1);
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::LEFT);
}

/*
Upcoming left weed with delta offset to the left by 1
*/
TEST(WeedAssigner, Test2)
{
    tf::Transform t;
    t.setOrigin(tf::Vector3(0, 1, 0.7));
    tf::Quaternion q;
    q.setRPY(0, 0, 0);
    t.setRotation(q);

    std::shared_ptr<WeedAssigner> wa = initialize(true, false, false,
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{1, 1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::NONE);
}

TEST(WeedAssigner, Test2point5)
{
    tf::Transform t;
    t.setOrigin(tf::Vector3(0, 1, 0.7));
    tf::Quaternion q;
    q.setRPY(0, 0, 0);
    t.setRotation(q);

    std::shared_ptr<WeedAssigner> wa = initialize(false, true, false,
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{0, 1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());

    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::MID);
}

/*
Upcoming for all, they are all in same location, so we choose mid in our code
*/
TEST(WeedAssigner, Test3)
{
    tf::Transform t;
    t.setOrigin(tf::Vector3(0, 0, 0.7));
    tf::Quaternion q;
    q.setRPY(0, 0, 0);
    t.setRotation(q);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{0, 0, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();
    // printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::MID);
}

tf::Transform getTransform(double x, double y, double z, double roll, double pitch, double yaw)
{
    tf::Transform t;
    t.setOrigin(tf::Vector3(x, y, z));
    tf::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    t.setRotation(q);
    return t;
}

/*
Upcoming for left, all present
*/
TEST(WeedAssigner, Test4)
{

    tf::Transform t_left = getTransform(0, 1, 0.7, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0.7, 0, 0, 0);
    tf::Transform t_right = getTransform(0, 0, 0.7, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{0, 1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    // printAssignments(wa->getFinalWeedAssignments());
    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::LEFT);
}

TEST(WeedAssigner, Test4point5)
{

    tf::Transform t_left = getTransform(0, 1, 0.7, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0, 0, 0, 0);
    tf::Transform t_right = getTransform(0, 0, 0, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{0, 1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    // printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::LEFT);
}

/*
Upcoming for right, all present
*/
TEST(WeedAssigner, Test5)
{

    tf::Transform t_left = getTransform(0, 1, 0.7, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0, 0, 0, 0);
    tf::Transform t_right = getTransform(0, -1, 0.7, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{0, -1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    //  printAssignments(wa->getFinalWeedAssignments());
    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::RIGHT);
}

TEST(WeedAssigner, Test5point5)
{

    tf::Transform t_left = getTransform(0, 1, 0.7, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0, 0, 0, 0);
    tf::Transform t_right = getTransform(0, -1, 0.7, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{0, -1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    //  printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::RIGHT);
}

/*
Upcoming for all, all present
*/
TEST(WeedAssigner, Test6)
{

    tf::Transform t_left = getTransform(0, 1, 0, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0, 0, 0, 0);
    tf::Transform t_right = getTransform(0, -1, 0, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{1, -1, 0}, {1, 0, 0}, {1, 1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    // printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), 3);
}

TEST(WeedAssigner, Test6point5)
{

    tf::Transform t_left = getTransform(0, 1, 0.7, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0.7, 0, 0, 0);
    tf::Transform t_right = getTransform(0, -1, 0.7, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{0, -1, 0}, {0, 0, 0}, {0, 1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    // printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::RIGHT);
    ASSERT_EQ(weed_assignments[1], WeedAssigner::DELTA_SELECTION::MID);
    ASSERT_EQ(weed_assignments[2], WeedAssigner::DELTA_SELECTION::LEFT);
}

/*
Upcoming for left, right, wa for mid, all present
*/
TEST(WeedAssigner, Test7)
{

    tf::Transform t_left = getTransform(0, 1, 0.7, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0.7, 0, 0, 0);
    tf::Transform t_right = getTransform(0, -1, 0, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({{1, -1, 0}, {0, 0, 0}, {1, 1, 0}});

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    //  printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[1], WeedAssigner::DELTA_SELECTION::MID);
    ASSERT_EQ(weed_assignments[2], WeedAssigner::DELTA_SELECTION::NONE);
}

/*
Overlap tests
*/

TEST(WeedAssigner, Test8)
{

    tf::Transform t_left = getTransform(0.5, 0.7, 0, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0.7, 0, 0, 0);
    tf::Transform t_right = getTransform(0.5, -0.7, 0, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({
        {0.0346215963364, -0.175228953362, 0}, // wa mid
        {0.499285340309, -0.322043478489, 0},  // uc mid
        {0.49404489994, 0.322807341814, 0},    //  uc mid
        {0.666826486588, 0.0617699027061, 0},  // uc mid
        {0.940550804138, -0.339645385742, 0},  // uc mid / right
        {0.920914649963, -0.33773124218, 0},   // uc mid / right
        {0.912392556667, 0.361205071211, 0}    // uc mid / left
    });

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    //  printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::MID);
    ASSERT_EQ(weed_assignments[1], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[2], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[3], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[4], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[5], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[6], WeedAssigner::DELTA_SELECTION::NONE);
}

TEST(WeedAssigner, Test9)
{

    tf::Transform t_left = getTransform(0.5, 0.7, 0.7, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0.7, 0, 0, 0);
    tf::Transform t_right = getTransform(0.5, -0.7, 0.7, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    // num uc mid -> 6
    // num uc right -> 2
    // num uc left -> 1
    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({
        {0.0346215963364, -0.175228953362, 0}, // wa mid
        {0.499285340309, -0.322043478489, 0},  // uc mid / wa right
        {0.49404489994, 0.322807341814, 0},    //  uc mid / wa left
        {0.666826486588, 0.0617699027061, 0},  // uc mid
        {0.940550804138, -0.339645385742, 0},  // uc mid / right
        {0.920914649963, -0.33773124218, 0},   // uc mid / right
        {0.912392556667, 0.361205071211, 0}    // uc mid / left
    });

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    // printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::MID);
    ASSERT_EQ(weed_assignments[1], WeedAssigner::DELTA_SELECTION::RIGHT);
    ASSERT_EQ(weed_assignments[2], WeedAssigner::DELTA_SELECTION::LEFT);
    ASSERT_EQ(weed_assignments[3], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[4], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[5], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[6], WeedAssigner::DELTA_SELECTION::NONE);
}

TEST(WeedAssigner, Test10)
{

    tf::Transform t_left = getTransform(0.35, 0.58, 0.7, 0, 0, 0);
    tf::Transform t_mid = getTransform(0, 0, 0.7, 0, 0, 0);
    tf::Transform t_right = getTransform(0.35, -0.58, 0.7, 0, 0, 0);

    std::shared_ptr<WeedAssigner> wa = initialize(true, true, true,
                                                  tf::StampedTransform(t_left, ros::Time(0), "base_footprint", left_delta_name),
                                                  tf::StampedTransform(t_mid, ros::Time(0), "base_footprint", mid_delta_name),
                                                  tf::StampedTransform(t_right, ros::Time(0), "base_footprint", right_delta_name));

    // num uc mid -> 3
    // num uc right -> 1
    // num uc left -> 0
    // num wa mid -> 4
    // num wa right -> 2
    // num wa left -> 2
    nexus_msgs::objectPoints::ConstPtr weed_msg = getPoints({
        {0.171914100647, -0.279783964157, 0},  // wa mid / wa right
        {0.386481016874, -0.23283135891, 0},   // wa right / uc mid
        {0.0535701662302, -0.129791498184, 0}, //  wa mid
        {0.516661763191, -0.182820215821, 0},  // uc mid / uc right
        {0.161565989256, 0.311386406422, 0},   // wa mid / wa left
        {0.322044789791, 0.282251149416, 0},   // uc mid / wa left
        {-0.214861527085, -0.219780161977, 0}  // wa mid
    });

    wa->callback(weed_msg);

    std::vector<WeedAssigner::DELTA_SELECTION> weed_assignments = wa->getFinalWeedAssignments();

    //  printAssignments(wa->getFinalWeedAssignments());

    ASSERT_EQ(weed_assignments.size(), weed_msg->boxes.size());
    ASSERT_EQ(weed_assignments[0], WeedAssigner::DELTA_SELECTION::RIGHT);
    ASSERT_EQ(weed_assignments[1], WeedAssigner::DELTA_SELECTION::RIGHT);
    ASSERT_EQ(weed_assignments[2], WeedAssigner::DELTA_SELECTION::MID);
    ASSERT_EQ(weed_assignments[3], WeedAssigner::DELTA_SELECTION::NONE);
    ASSERT_EQ(weed_assignments[4], WeedAssigner::DELTA_SELECTION::LEFT);
    ASSERT_EQ(weed_assignments[5], WeedAssigner::DELTA_SELECTION::LEFT);
    ASSERT_EQ(weed_assignments[6], WeedAssigner::DELTA_SELECTION::MID);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_weed_assigneer");
    return RUN_ALL_TESTS();
}
