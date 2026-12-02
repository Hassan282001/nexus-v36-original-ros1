#include "uwui/ui_feedback.hpp"
#include <geographic_msgs/GeoPose.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float32.h>
#include <string>
#include <tf/tf.h>

UIFeedback::UIFeedback(ros::NodeHandle &nh)
{
    llh_sub = nh.subscribe("/nexus/gps_mid/fix", 1, &UIFeedback::llh_cb, this);
    rotation_sub = nh.subscribe("odom_topic", 1, &UIFeedback::rotation_cb, this);
    state_pub = std::make_unique<LatchedPublisher<std::string, std_msgs::String>>(nh, "idle", "navigation/feedback/state", [](std::string &data) -> std_msgs::String
                                                                                  {std_msgs::String msg; msg.data = data; return msg; });
    row_pub = std::make_unique<LatchedPublisher<int, std_msgs::Int32>>(nh, -1, "navigation/feedback/row", [](int &data) -> std_msgs::Int32
                                                                       {std_msgs::Int32 msg; msg.data = data; return msg; });
    mapid_pub = std::make_unique<LatchedPublisher<std::string, std_msgs::String>>(nh, "", "navigation/feedback/mapid", [](std::string &data) -> std_msgs::String
                                                                                  {std_msgs::String msg; msg.data = data; return msg; });
    in_task_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "navigation/feedback/in_task", [](bool &data) -> std_msgs::Bool
                                                                           {std_msgs::Bool msg; msg.data = data; return msg; });
    pause_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "navigation/feedback/pause", [](bool &data) -> std_msgs::Bool
                                                                         {std_msgs::Bool msg; msg.data = data; return msg; });
    on_row_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "navigation/feedback/on_row", [](bool &data) -> std_msgs::Bool
                                                                          {std_msgs::Bool msg; msg.data = data; return msg; });
    task_pub = std::make_unique<LatchedPublisher<std::vector<int>, std_msgs::Int32MultiArray>>(nh, std::vector<int>(), "navigation/feedback/task", [](std::vector<int> &data) -> std_msgs::Int32MultiArray
                                                                                               {std_msgs::Int32MultiArray msg; msg.data = data; return msg; });
    position_pub = nh.advertise<geographic_msgs::GeoPose>("navigation/feedback/position", 5, true);
    rotation_pub = nh.advertise<std_msgs::Float64>("navigation/feedback/rotation", 5, true);

    estop_state_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "navigation/feedback/estop", [](bool &data) -> std_msgs::Bool
                                                                               {std_msgs::Bool msg; msg.data = data; return msg; });
    estop_state_poller = std::make_unique<StatusServicePoll<bool, nexus_action_service_definition::readPLCRegister>>(
        nh, false, "/nexus/read_plc_register",
        []() -> nexus_action_service_definition::readPLCRegister
        { nexus_action_service_definition::readPLCRegister msg; msg.request.reg = 44; return msg; },
        [](nexus_action_service_definition::readPLCRegister &res) -> bool
        { return res.response.value; });

    left_gripper_state_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "navigation/feedback/gripper/left", [](bool &data) -> std_msgs::Bool
                                                                                      {std_msgs::Bool msg; msg.data = data; return msg; });
    left_gripper_state_poller = std::make_unique<StatusServicePoll<bool, nexus_action_service_definition::readPLCRegister>>(
        nh, false, "/nexus/read_plc_register",
        []() -> nexus_action_service_definition::readPLCRegister
        { nexus_action_service_definition::readPLCRegister msg; msg.request.reg = 58; return msg; },
        [](nexus_action_service_definition::readPLCRegister &res) -> bool
        { return res.response.value; });

    middle_gripper_state_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "navigation/feedback/gripper/mid", [](bool &data) -> std_msgs::Bool
                                                                                        {std_msgs::Bool msg; msg.data = data; return msg; });
    middle_gripper_state_poller = std::make_unique<StatusServicePoll<bool, nexus_action_service_definition::readPLCRegister>>(
        nh, false, "/nexus/read_plc_register",
        []() -> nexus_action_service_definition::readPLCRegister
        { nexus_action_service_definition::readPLCRegister msg; msg.request.reg = 59; return msg; },
        [](nexus_action_service_definition::readPLCRegister &res) -> bool
        { return res.response.value; });
    right_gripper_state_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(nh, false, "navigation/feedback/gripper/right", [](bool &data) -> std_msgs::Bool
                                                                                       {std_msgs::Bool msg; msg.data = data; return msg; });
    right_gripper_state_poller = std::make_unique<StatusServicePoll<bool, nexus_action_service_definition::readPLCRegister>>(
        nh, false, "/nexus/read_plc_register",
        []() -> nexus_action_service_definition::readPLCRegister
        { nexus_action_service_definition::readPLCRegister msg; msg.request.reg = 60; return msg; },
        [](nexus_action_service_definition::readPLCRegister &res) -> bool
        { return res.response.value; });

    weeding_pub = std::make_unique<LatchedPublisher<bool, std_msgs::Bool>>(
        nh, false, "navigation/feedback/weeding",
        [](bool &data) -> std_msgs::Bool
        {
            std_msgs::Bool msg;
            msg.data = data;
            return msg;
        });

    offset_state_pub = std::make_unique<LatchedPublisher<double, std_msgs::Float32>>(nh, 0, "navigation/feedback/offset", [](double &data) -> std_msgs::Float32
                                                                                     {std_msgs::Float32 msg; msg.data = data; return msg; });
    offset_state_poller = std::make_unique<StatusServicePoll<double, nexus_waypoint_follow::offset_value>>(
        nh, 0, "/nexus/navigation/map/offset",
        []() -> nexus_waypoint_follow::offset_value
        { nexus_waypoint_follow::offset_value msg; return msg; },
        [](nexus_waypoint_follow::offset_value &res) -> double
        { return (double)res.response.value; });
}

UIFeedback::~UIFeedback() {}
void UIFeedback::llh_cb(const sensor_msgs::NavSatFixConstPtr &msg)
{
    geographic_msgs::GeoPose pose;
    pose.position.latitude = msg->latitude;
    pose.position.longitude = msg->longitude;
    position_pub.publish(pose);
}
void UIFeedback::rotation_cb(const nav_msgs::OdometryConstPtr &msg)
{
    tf::Quaternion q(msg->pose.pose.orientation.x,
                     msg->pose.pose.orientation.y,
                     msg->pose.pose.orientation.z,
                     msg->pose.pose.orientation.w);

    tf::Matrix3x3 m(q);
    double y, p, r;
    m.getEulerYPR(y, p, r);
    std_msgs::Float64 rot;
    rot.data = y * 180 / M_PI;
    rot.data -= 90;
    rot.data *= -1;
    rotation_pub.publish(rot);
}

void UIFeedback::set_map_name(std::string name)
{
    mapid_pub->publish(name);
}

void UIFeedback::set_task(std::vector<int> task)
{
    task_pub->publish(task);
}

void UIFeedback::publish(
    const nexus_waypoint_follow::FeedbackDataConstPtr &msg)
{
    weeding_pub->publish(msg->weeding);
    state_pub->publish(msg->state);
    row_pub->publish(msg->current_row);
    in_task_pub->publish(msg->in_task);
    pause_pub->publish(msg->pause);
    on_row_pub->publish(msg->on_row);
    estop_state_pub->publish(estop_state_poller->get_result());
    left_gripper_state_pub->publish(left_gripper_state_poller->get_result());
    right_gripper_state_pub->publish(right_gripper_state_poller->get_result());
    middle_gripper_state_pub->publish(middle_gripper_state_poller->get_result());
    offset_state_pub->publish(offset_state_poller->get_result());
}