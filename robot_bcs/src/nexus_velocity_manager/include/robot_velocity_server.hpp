#pragma once

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <actionlib/server/simple_action_server.h>
#include <thread>
#include <geometry_msgs/Vector3.h>

#include "nexus_velocity_manager/VelocityAction.h"
#include <mutex>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>

class RobotVelocityServer
{
    std::thread _control_thread;
    bool _control_thread_boolean;

    double _threshold;
    bool _hold_slow = false;
    geometry_msgs::Vector3 _odom;
    bool _odom_recieved = false;
    double _slow_speed;
    double _fast_speed;
    bool _enable_modulation = true;
    ros::Rate _rate;
    ros::NodeHandle _nh;
    ros::NodeHandle _pnh;
    ros::Publisher _publisher;
    ros::Subscriber _subscriber;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_velocity_manager::VelocityAction>> _as;

    std::mutex _speed_command_lock;

    std::shared_ptr<ddynamic_reconfigure::DDynamicReconfigure> ddr;
    void setupReconfigure();

public:
    RobotVelocityServer(ros::NodeHandle nh, ros::NodeHandle pnh);
    ~RobotVelocityServer();
    void initializeThread();

private:
    void odom_cb(const nav_msgs::Odometry &msg);
    void action_cb(const nexus_velocity_manager::VelocityGoalConstPtr &goal);
    void control();
    void fastSpeedCb(double v);
    void slowSpeedCb(double v);
    void enableModulationCb(bool);
};