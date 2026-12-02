#pragma once
#include <ros/ros.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <geometry_msgs/Twist.h>

class SpeedService
{
public:
    SpeedService();
    SpeedService(ros::NodeHandle &nh, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr);

    double get_speed(bool overcrop, bool slow_exit, double distance);

private:
    void velocity_cb(const geometry_msgs::Twist &msg);
    void linear_cb(double value);
    void linear_overcrop_cb(double value);
    ros::Subscriber _velocity_sub;
    double _linear_speed_overcrop = 0.05;
    double _linear_speed = 0.15;
};