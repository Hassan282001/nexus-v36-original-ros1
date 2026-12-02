#pragma once
#include <ros/ros.h>
#include <vector>
#include <nav_msgs/Odometry.h>

#define MAX_BUFFER 5

class PositionService
{
public:
    PositionService(ros::NodeHandle &nh, std::string topic);
    ~PositionService();
    std::pair<double, double> get_position();
    double get_timestamp_sec();
    double get_yaw();
    double get_roll();

private:
    void position_CB(const nav_msgs::OdometryConstPtr &msg);

    double _last_rcv_sec;
    std::pair<double, double> _position;
    double _yaw = 0;
    double _pitch = 0;
    double _roll = 0;

    ros::Subscriber _position_sub;
};