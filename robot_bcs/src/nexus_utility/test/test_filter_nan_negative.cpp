#include <gtest/gtest.h>
#include <ros/ros.h>
#include "detections_sync.h"

void printmsg(std::vector<nexus_msgs::objectPoint> msg)
{
    for (auto i : msg)
    {
        std::cout << "id " << i.id << '\n';
        std::cout << "class name " << i.class_id << '\n';
        if (i.cam.size())
        {
            std::cout << "cam " << i.cam[0] << ' ' << i.cam[1] << ' ' << i.cam[2] << '\n';
        }

        if (i.soil.size())
        {
            std::cout << "soil " << i.soil[0] << ' ' << i.soil[1] << ' ' << i.soil[2] << '\n';
        }

        std::cout << '\n';
    }
}

nexus_msgs::objectPoint getMeasurement(
    double x_base, double y_base, double z_base,
    double x_cam, double y_cam, double z_cam,
    double x_soil, double y_soil, double z_soil, int16_t class_id, uint32_t id)
{
    nexus_msgs::objectPoint m;

    m.id = id;
    m.base.resize(3);
    m.base[0] = x_base;
    m.base[1] = y_base;
    m.base[2] = z_base;

    m.cam.resize(3);
    m.cam[0] = x_cam;
    m.cam[1] = y_cam;
    m.cam[2] = z_cam;

    m.soil.resize(3);
    m.soil[0] = x_soil;
    m.soil[1] = y_soil;
    m.soil[2] = z_soil;

    m.class_name = class_id;
    return m;
}

bool isIdIn(std::vector<nexus_msgs::objectPoint> msg, uint32_t id)
{
    std::vector<nexus_msgs::objectPoint>::iterator it = msg.begin();
    while (it != msg.end())
    {
        if (id == it->id)
            return true;

        ++it;
    }
    return false;
}

TEST(VelocityProject, Test1)
{

    double dt = 0;
    std::vector<nexus_msgs::objectPoint> msg;

    nexus_msgs::objectPoint pt;
    pt = getMeasurement(
        0, 0, 0,
        0, 0, 0.6,
        0, 0, 0.6,
        2, 0);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, 0.6,
        0, 0, 0.6,
        2, 1);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, -0.6,
        0, 0, 0.6,
        2, 2);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, std::nan(""),
        0, 0, 0.6,
        2, 3);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, 0.6,
        0, 0, -0.6,
        2, 4);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, 0.6,
        0, 0, std::nan(""),
        2, 5);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, 0.6,
        0, 0, 0.6,
        1, 6);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, 0.6,
        0, 0, 0.6,
        1, 7);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, -0.6,
        0, 0, 0.6,
        1, 8);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, std::nan(""),
        0, 0, 0.6,
        1, 9);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, 0.6,
        0, 0, -0.6,
        1, 10);
    msg.push_back(pt);

    pt = getMeasurement(
        0, 0, 0,
        0, 0, 0.6,
        0, 0, std::nan(""),
        1, 11);
    msg.push_back(pt);
    printmsg(msg);

    filterNan(msg);
    filterNegative(msg);
    std::cout << "After" << '\n';

    std::cout << "0 " << isIdIn(msg, 0) << '\n';
    std::cout << "1 " << isIdIn(msg, 1) << '\n';
    std::cout << "2 " << isIdIn(msg, 2) << '\n';
    std::cout << "3 " << isIdIn(msg, 3) << '\n';
    std::cout << "4 " << isIdIn(msg, 4) << '\n';
    std::cout << "5 " << isIdIn(msg, 5) << '\n';
    std::cout << "6 " << isIdIn(msg, 6) << '\n';
    std::cout << "7 " << isIdIn(msg, 7) << '\n';
    std::cout << "8 " << isIdIn(msg, 8) << '\n';
    std::cout << "9 " << isIdIn(msg, 9) << '\n';
    std::cout << "10 " << isIdIn(msg, 10) << '\n';
    std::cout << "11 " << isIdIn(msg, 11) << '\n';

    printmsg(msg);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_filter_nan_negative");
    return RUN_ALL_TESTS();
}
