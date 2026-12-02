#pragma once
#include <ros/ros.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include "states.hpp"

class NavigationBlackBoard
{
public:
    NavigationBlackBoard(ros::NodeHandle &nh,
                         std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &nav_ddr,
                         std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &thr_ddr);
    void soft_clear();
    void hard_clear();
    NODE_EXECUTION_STATUS execution_status = NODE_EXECUTION_STATUS::NO_ERROR;
    double angular_velocity = 0;
    double linear_velocity = 0;

    double orientation_tolerance = 0.15;
    double path_tolerance = 0.15;

    double angular_goal_threshold = 0.03;
    double distance_goal_threshold = 0.03;

    bool enable_path_tolerance = false;

    bool complete = false;
    bool reverse = false;

private:
    void path_tolerance_cb(double v);
    void orientation_tolerance_cb(double v);
    void angular_goal_threshold_cb(double v);
    void distance_goal_threshold_cb(double v);
    void enable_path_tolerance_cb(bool v);
};