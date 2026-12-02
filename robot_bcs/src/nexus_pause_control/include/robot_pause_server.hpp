#pragma once

#include <ros/ros.h>
#include "nexus_pause_control/CheckPause.h"
#include "nexus_pause_control/PauseAction.h"
#include <nav_msgs/Odometry.h>
#include <actionlib/server/simple_action_server.h>
#include <thread>
#include <geometry_msgs/Vector3.h>

class RobotPauseServer
{
    std::thread _control_thread;
    bool _control_thread_boolean;

    double _threshold = pow(0.01, 2);
    bool _hold_pause = false;
    geometry_msgs::Vector3 _odom;
    bool _odom_recieved = false;

    ros::NodeHandle _nh;
    ros::NodeHandle _pnh;
    ros::Publisher _publisher;
    ros::Subscriber _subscriber;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_pause_control::PauseAction>> _as;

public:
    RobotPauseServer(ros::NodeHandle nh, ros::NodeHandle pnh);
    ~RobotPauseServer();
    void initializeThread();

private:
    void odom_cb(const nav_msgs::Odometry &msg);
    void action_cb(const nexus_pause_control::PauseGoalConstPtr &goal);
    void control();
};