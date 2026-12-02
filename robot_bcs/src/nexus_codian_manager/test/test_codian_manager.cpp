#include "broadcaster.hpp"
#include <gtest/gtest.h>
#include "codian_manager.h"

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
                                  ros::Time(0), ros::Duration(3));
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

TEST(CodianManager, test1)
{

    ros::Time::init();
    ros::Time time = ros::Time::now();

    std::string delta_name = "delta1";
    setTransform(0, 0, 0, 0, 0, 0, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta1"] = 2.0;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager = CodianManager(true);
    manager.registerCodian(delta_name);

    std::vector<std::pair<double, double>> wall_points = manager.getDeltaWallCoordinate();

    ASSERT_EQ(wall_points.size(), 2);

    ASSERT_NEAR(wall_points[0].first, -10, 1e-5);
    ASSERT_NEAR(wall_points[0].second, 2.0, 1e-5);

    ASSERT_NEAR(wall_points[1].first, 10, 1e-5);
    ASSERT_NEAR(wall_points[1].second, 2.0, 1e-5);
}

TEST(CodianManager, test2)
{

    ros::Time::init();

    std::string delta_name = "delta2";
    ros::Time time = ros::Time::now();
    setTransform(0, 0, 0, 0, 0, M_PI / 2, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta2"] = 0.9015;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager = CodianManager(true);
    manager.registerCodian(delta_name);

    std::vector<std::pair<double, double>> wall_points = manager.getDeltaWallCoordinate();

    ASSERT_NEAR(wall_points[0].first, 0.9015, 1e-5);
    ASSERT_NEAR(wall_points[0].second, 10, 1e-5);

    ASSERT_NEAR(wall_points[1].first, 0.9015, 1e-5);
    ASSERT_NEAR(wall_points[1].second, -10, 1e-5);
}

TEST(CodianManager, test3)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 0, 0, 0, 0, M_PI, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 0.410;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager = CodianManager(true);
    manager.registerCodian(delta_name);

    std::vector<std::pair<double, double>> wall_points = manager.getDeltaWallCoordinate();

    ASSERT_NEAR(wall_points[0].first, 10, 1e-5);
    ASSERT_NEAR(wall_points[0].second, -0.410, 1e-5);

    ASSERT_NEAR(wall_points[1].first, -10, 1e-5);
    ASSERT_NEAR(wall_points[1].second, -0.410, 1e-5);
}

TEST(CodianManager, test4)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 1, 0, 0, 0, M_PI / 2, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 1.5;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    ASSERT_NEAR(manager.getLeftSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getLeftSideVector().getY(), 1.35, 1e-5);

    ASSERT_NEAR(manager.getRightSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getRightSideVector().getY(), 0.6, 1e-5);
}

TEST(CodianManager, test5)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 1, 0, 0, 0, M_PI / 2, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 1.2;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    ASSERT_NEAR(manager.getLeftSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getLeftSideVector().getY(), 1.2, 1e-5);

    ASSERT_NEAR(manager.getRightSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getRightSideVector().getY(), 0.6, 1e-5);
}

TEST(CodianManager, test6)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 1, 0, 0, 0, M_PI, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 1.2;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    ASSERT_NEAR(manager.getLeftSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getLeftSideVector().getY(), 1.2, 1e-5);

    ASSERT_NEAR(manager.getRightSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getRightSideVector().getY(), 0.6, 1e-5);
}

TEST(CodianManager, test7)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 1, 0, 0, 0, -M_PI / 2, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 1.2;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    ASSERT_NEAR(manager.getLeftSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getLeftSideVector().getY(), 1.2, 1e-5);

    ASSERT_NEAR(manager.getRightSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getRightSideVector().getY(), 0.65, 1e-5);
}

TEST(CodianManager, test8)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, -1, 0, 0, 0, -M_PI / 2, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 1.2;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    ASSERT_NEAR(manager.getLeftSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getLeftSideVector().getY(), -0.6, 1e-5);

    ASSERT_NEAR(manager.getRightSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getRightSideVector().getY(), -1.35, 1e-5);
}

TEST(CodianManager, test9)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, -1, 0, 0, 0, -M_PI / 2, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = -1.1;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    ASSERT_NEAR(manager.getLeftSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getLeftSideVector().getY(), -0.6, 1e-5);

    ASSERT_NEAR(manager.getRightSideVector().getX(), 0, 1e-5);
    ASSERT_NEAR(manager.getRightSideVector().getY(), -1.1, 1e-5);
}

TEST(CodianManager, test10)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 0, 0, 0, 0, 0, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 1;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    bool ret;

    ret = manager.isInFront(1, 0, 0);
    ASSERT_EQ(ret, true);
    ret = manager.isInFront(0.1, 0, 0);
    ASSERT_EQ(ret, true);
    ret = manager.isInFront(0.1, 0.1, 0);
    ASSERT_EQ(ret, true);
    ret = manager.isInFront(0.1, -0.1, 0);
    ASSERT_EQ(ret, true);
    ret = manager.isInFront(0.1, 0.35, 0);
    ASSERT_EQ(ret, true);

    ret = manager.isInFront(-1, 0, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(-0.1, 0, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(-0.1, 0.1, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(-0.1, -0.1, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(-0.1, 0.35, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isInFront(0.1, 0.5, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(0.1, -0.5, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(0.1, -0.41, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(0.1, 0.41, 0);
    ASSERT_EQ(ret, false);
}

TEST(CodianManager, test11)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 1, 0, 0, 0, 0, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 2;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    bool ret;

    ret = manager.isInFront(1, 1, 0);
    ASSERT_EQ(ret, true);
    ret = manager.isInFront(0.1, 1, 0);
    ASSERT_EQ(ret, true);
    ret = manager.isInFront(0.1, 1.1, 0);
    ASSERT_EQ(ret, true);
    ret = manager.isInFront(0.1, 0.9, 0);
    ASSERT_EQ(ret, true);
    ret = manager.isInFront(0.1, 1.35, 0);
    ASSERT_EQ(ret, true);

    ret = manager.isInFront(-1, 1, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(-0.1, 1, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(-0.1, 1.1, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(-0.1, 0.9, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(-0.1, 1.35, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isInFront(0.1, 1.5, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(0.1, -1.5, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(0.1, -1.41, 0);
    ASSERT_EQ(ret, false);
    ret = manager.isInFront(0.1, 1.41, 0);
    ASSERT_EQ(ret, false);
}

TEST(CodianManager, test12)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 1, 0, 0, 0, M_PI / 2, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 1;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    bool ret;

    ret = manager.isInFront(1, 1, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isInFront(1, 1.34, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isInFront(1, 0.61, 0);
    ASSERT_EQ(ret, true);

    ret = manager.isInFront(-1, 0.61, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isInFront(-0.01, 0.61, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isInFront(1, 1.36, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isInFront(1, 0.59, 0);
    ASSERT_EQ(ret, false);
}

TEST(CodianManager, test13)
{

    ros::Time::init();

    std::string delta_name = "delta3";
    ros::Time time = ros::Time::now();
    setTransform(0, 1, 0, 0, 0, M_PI / 2, time, "base_footprint", delta_name);

    ros::NodeHandle nh;

    std::map<std::string, double> codian_wall_map;
    codian_wall_map["delta3"] = 1;
    nh.setParam("/codian_wall_map", codian_wall_map);

    CodianManager manager;
    manager.registerCodian(delta_name);

    bool ret;

    ret = manager.isBehind(-1, 1, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isBehind(-1, 1.34, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isBehind(-1, 0.61, 0);
    ASSERT_EQ(ret, true);

    ret = manager.isBehind(1, 0.61, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isBehind(0.01, 0.61, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isBehind(-1, 1.36, 0);
    ASSERT_EQ(ret, false);

    ret = manager.isBehind(-1, 0.59, 0);
    ASSERT_EQ(ret, false);
}
int main(int argc, char *argv[])
{
    ros::init(argc, argv, "test_codian_manager");
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
