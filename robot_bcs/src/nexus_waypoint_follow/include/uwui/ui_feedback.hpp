#pragma once
#include "uwui/latched_publisher.hpp"
#include <nav_msgs/Odometry.h>
#include <nexus_action_service_definition/readPLCRegister.h>
#include <nexus_waypoint_follow/FeedbackData.h>
#include <nexus_waypoint_follow/offset_value.h>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/String.h>
#include <std_msgs/Float32.h>

class UIFeedback
{
public:
    UIFeedback(ros::NodeHandle &nh);
    ~UIFeedback();
    void publish(const nexus_waypoint_follow::FeedbackDataConstPtr &msg);
    void set_map_name(std::string name);
    void set_task(std::vector<int> task);

private:
    void llh_cb(const sensor_msgs::NavSatFixConstPtr &msg);
    void rotation_cb(const nav_msgs::OdometryConstPtr &msg);

    ros::Subscriber llh_sub;
    ros::Subscriber rotation_sub;
    ros::Publisher position_pub;
    ros::Publisher rotation_pub;

    std::unique_ptr<LatchedPublisher<std::string, std_msgs::String>> state_pub;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> weeding_pub;
    std::unique_ptr<LatchedPublisher<int, std_msgs::Int32>> row_pub;
    std::unique_ptr<LatchedPublisher<std::string, std_msgs::String>> mapid_pub;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> in_task_pub;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> pause_pub;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> on_row_pub;
    std::unique_ptr<LatchedPublisher<std::vector<int>, std_msgs::Int32MultiArray>> task_pub;
    
    std::unique_ptr<StatusServicePoll<bool, nexus_action_service_definition::readPLCRegister>> estop_state_poller;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> estop_state_pub;
    
    std::unique_ptr<StatusServicePoll<bool, nexus_action_service_definition::readPLCRegister>> left_gripper_state_poller;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> left_gripper_state_pub;
    
    std::unique_ptr<StatusServicePoll<bool, nexus_action_service_definition::readPLCRegister>> right_gripper_state_poller;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> right_gripper_state_pub;
    
    std::unique_ptr<StatusServicePoll<bool, nexus_action_service_definition::readPLCRegister>> middle_gripper_state_poller;
    std::unique_ptr<LatchedPublisher<bool, std_msgs::Bool>> middle_gripper_state_pub;
    
    std::unique_ptr<StatusServicePoll<double, nexus_waypoint_follow::offset_value>> offset_state_poller;
    std::unique_ptr<LatchedPublisher<double, std_msgs::Float32>> offset_state_pub;
};