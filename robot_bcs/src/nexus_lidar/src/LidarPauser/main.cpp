#include <algorithm>

#include "ros/ros.h"
#include "sensor_msgs/LaserScan.h"

#include <ddynamic_reconfigure/ddynamic_reconfigure.h>

#include "LidarPauser.hpp"

const std::string IS_FRONT_LIDAR = "~is_front_lidar";
const std::string LIDAR_TOPIC_PARAM = "~lidar_topic";
const std::string LIDAR_DISTANCE_THRESHOLD_PARAM = "~distance_threshold";
const std::string LIDAR_TRIGGER_TIMEOUT_PARAM = "~trigger_timeout";
const std::string LIDAR_UNTRIGGER_TIMEOUT_PARAM = "~untrigger_timeout";
const std::string LIDAR_ENABLE_ON_START_PARAM = "~activate_on_start";

int main(int argc, char **argv)
{
    ros::init(argc, argv, "nexus_lidar", ros::init_options::AnonymousName);
    ros::NodeHandle nodeHandle("~/lidar");

    bool isFrontLidar;
    if (!ros::param::get(IS_FRONT_LIDAR, isFrontLidar))
    {
        ROS_ERROR("is_front_lidar parameter undefined");
        return -1;
    }
    ROS_INFO("Is Front Lidar: %s", isFrontLidar ? "true" : "false");

    std::string lidarTopic;
    if (!ros::param::get(LIDAR_TOPIC_PARAM, lidarTopic))
    {
        ROS_ERROR("lidar_topic parameter undefined");
        return -1;
    }
    ROS_INFO("Lidar Topic: %s", lidarTopic.c_str());

    double distanceThreshold;
    if (!ros::param::get(LIDAR_DISTANCE_THRESHOLD_PARAM, distanceThreshold))
    {
        ROS_ERROR("distance_threshold parameter undefined");
        return -1;
    }
    ROS_INFO("Distance Threshold: %f", distanceThreshold);

    double triggerTimeout;
    if (!ros::param::get(LIDAR_TRIGGER_TIMEOUT_PARAM, triggerTimeout))
    {
        ROS_ERROR("trigger_timeout parameter undefined");
        return -1;
    }
    ROS_INFO("Trigger Timeout: %f", triggerTimeout);

    double untriggerTimeout;
    if (!ros::param::get(LIDAR_UNTRIGGER_TIMEOUT_PARAM, untriggerTimeout))
    {
        ROS_ERROR("untrigger_timeout parameter undefined");
        return -1;
    }
    ROS_INFO("Untrigger Timeout: %f", untriggerTimeout);

    bool activateOnStart;
    if (!ros::param::get(LIDAR_ENABLE_ON_START_PARAM, activateOnStart))
    {
        ROS_ERROR("activate_on_start parameter undefined");
        return -1;
    }
    ROS_INFO("Activate on Start: %s", activateOnStart ? "true" : "false");

    LidarPauser lidarPauser(nodeHandle, isFrontLidar, lidarTopic, distanceThreshold, triggerTimeout, untriggerTimeout, activateOnStart);

    ros::Rate rate(20);
    while (ros::ok())
    {
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}