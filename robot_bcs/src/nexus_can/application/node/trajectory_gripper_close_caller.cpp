#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include "nexus_action_service_definition/GripperAction.h"
#include <thread>
#include <chrono>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "action_caller");
    ros::NodeHandle nh, pnh("~");

    std::string delta_name;
    pnh.param<std::string>("delta_name", delta_name, "mid");
    std::string action_server_name;

    double sleep_time_between;
    pnh.param<double>("sleep_time_between", sleep_time_between, 1.0);

    bool close;
    pnh.param<bool>("close", close, true);

    if (delta_name == "left")
    {
        action_server_name = "left_gripper_action";
    }
    else if (delta_name == "mid")
    {
        action_server_name = "mid_gripper_action";
    }
    else if (delta_name == "right")
    {
        action_server_name = "right_gripper_action";
    }
    else
    {
        ROS_ERROR("Invalid delta name %s, defaulting to mid...", delta_name.c_str());
    }

    actionlib::SimpleActionClient<nexus_action_service_definition::GripperAction> m_gripper_client(action_server_name, true);
    m_gripper_client.waitForServer();
    ROS_INFO("Connected To Gripper Server!");

    while (ros::ok())
    {
        nexus_action_service_definition::GripperGoal goal;
        goal.close = close;
        m_gripper_client.sendGoal(goal);

        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(sleep_time_between * 1000)));

        nexus_action_service_definition::GripperGoal goal2;
        goal2.close = !close;
        m_gripper_client.sendGoal(goal2);

        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(sleep_time_between * 1000)));
    }

    return 0;
}