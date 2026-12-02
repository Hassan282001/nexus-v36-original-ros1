#pragma once
#include "uwui/echo_client.hpp"
#include "uwui/ui_feedback.hpp"
#include <actionlib/client/simple_action_client.h>
#include <geographic_msgs/GeographicMap.h>
#include <nexus_pause_control/PauseAction.h>
#include <nexus_waypoint_follow/navigation_taskAction.h>
#include <nexus_waypoint_follow/pause.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/String.h>
#include <std_msgs/Float32.h>

const int LEFT_GRIPPER_REG = 58;
const int MID_GRIPPER_REG = 59;
const int RIGHT_GRIPPER_REG = 60;

class UIClient {
public:
  UIClient(ros::NodeHandle &nh);
  ~UIClient();

private:
  void offset_request(const std_msgs::Float32ConstPtr &msg);
  void pause_request(const std_msgs::BoolConstPtr &msg);
  void close_gripper_request(const std_msgs::StringConstPtr &msg);
  void open_gripper_request(const std_msgs::StringConstPtr &msg);
  void start_task(const geographic_msgs::GeographicMapConstPtr &msg);
  void stop_request(const std_msgs::EmptyConstPtr &msg);
  void feedback_cb(const nexus_waypoint_follow::FeedbackDataConstPtr &msg);

  ros::Subscriber feedback_sub;
  ros::Subscriber _pause_sub;
  ros::Subscriber _start_task_sub;
  ros::Subscriber _stop_sub;
  ros::Subscriber _open_gripper_sub;
  ros::Subscriber _close_gripper_sub;
  ros::Subscriber _nav_offset_sub;

  ros::ServiceClient _navigation_pause_client;
  ros::ServiceClient _write_to_plc_client;

  std::unique_ptr<actionlib::SimpleActionClient<
      nexus_waypoint_follow::navigation_taskAction>>
      _navigation_action_client;
  std::unique_ptr<UIFeedback> ui_feedback;
  std::unique_ptr<EchoClient> ping_client;
};
