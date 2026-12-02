#pragma once
#include <ros/ros.h>
#include <std_msgs/Empty.h>

class EchoClient
{
public:
    EchoClient(ros::NodeHandle &nh, std::string ping, std::string echo);
    void send_echo();
    bool ping_source_available();

private:
    void ping_cb(const std_msgs::EmptyConstPtr &msg);
    ros::Publisher echo_pub;
    ros::Subscriber ping_sub;
    double _last_ping = 0;
};