#pragma once
#include <geometry_msgs/Point32.h>
#include <math.h>
#include <ros/ros.h>
#include <std_msgs/Float64.h>

class RollAdjustator
{

public:
    RollAdjustator(ros::NodeHandle _nh);
    RollAdjustator(ros::NodeHandle &_nh, double min_value);
    ~RollAdjustator();
    geometry_msgs::Point32 evaluate(const geometry_msgs::Point32 &pos, const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2, const double roll, const double yaw);
    void set_wheel_to_center(double wheel_to_wheel_inch);

private:
    bool check_left(const geometry_msgs::Point32 &pos, const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2, double yaw);
    double polar_to_cartesian_difference(const double roll);
    bool is_aligned(const double yaw, const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2);
    double compute_heading(const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2);
    geometry_msgs::Point32 perpendicular_shift(const geometry_msgs::Point32 &pos, const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2, const double difference);

    double _min_eval = INFINITY;
    double _r = 0.0;
    ros::Publisher _roll_pub;
    std_msgs::Float64 _roll_msg;
};
