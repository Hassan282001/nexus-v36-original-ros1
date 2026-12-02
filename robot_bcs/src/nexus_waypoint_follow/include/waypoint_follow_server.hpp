#pragma once
#include "StateMachine/state_node.hpp"
#include "uwui/latched_publisher.hpp"
#include <actionlib/client/simple_action_client.h>
#include <actionlib/server/simple_action_server.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <nexus_pause_control/PauseAction.h>
#include <nexus_waypoint_follow/navigation_taskAction.h>
#include <nexus_waypoint_follow/pause.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_srvs/SetBool.h>

class WaypointFollowServer
{
public:
    WaypointFollowServer(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~WaypointFollowServer();

private:
    void set_state_machine();
    void send_correction();
    void send_feedback();
    void action_cb(const nexus_waypoint_follow::navigation_taskGoalConstPtr &req);
    void control();
    void zone_check();
    void publish_is_over_crop();
    bool start_is_over_crop(std_srvs::SetBool::Request &req,
                            std_srvs::SetBool::Response &rep);

    bool pause_cb(
        nexus_waypoint_follow::pause::Request &req,
        nexus_waypoint_follow::pause::Response &rep);
    bool set_map(int extension_distance, const std::vector<nav_msgs::Path> &map);
    void print_state();
    void publish_feedback();

    bool _weeding_state = false;
    bool _pause = false;
    bool _pause_action_state = false;
    bool _is_over_crop_publisher_state = false;
    bool _is_in_row_publisher_state = false;
    bool _lock_logging = false;
    bool _initial_zone_check_state = false;
    double _last_logging = 0;

    std::unique_ptr<NavigationBlackBoard> _blackboard;
    std::unique_ptr<NavigationController> _navigation_controller;
    std::vector<std::unique_ptr<StateNode>> _state_vector;
    NAVIGATION_STATE _state = IDLE;
    ros::Rate _rate;

    ros::Timer _feedback_timer;
    ros::NodeHandle &_nh;
    ros::NodeHandle &_pnh;
    ros::ServiceServer _pause_service;
    ros::ServiceServer _map_service;
    ros::ServiceServer _set_weeding_service;

    ros::Publisher _vel_pub;
    ros::Publisher _vel_lock_pub;
    ros::Publisher _feedback_pub;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> _is_over_crop_pub;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> _is_in_row_pub;

    std::unique_ptr<actionlib::SimpleActionServer<nexus_waypoint_follow::navigation_taskAction>> _action_server;
    std::unique_ptr<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>> _pause_action_client;

    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> _pid_ddr;
    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> _nav_ddr;
    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> _thr_ddr;
};