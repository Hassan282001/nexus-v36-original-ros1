#include "uwui/echo_client.hpp"

EchoClient::EchoClient(ros::NodeHandle &nh, std::string ping, std::string echo)
{
    ping_sub = nh.subscribe(ping, 5, &EchoClient::ping_cb, this);
    echo_pub = nh.advertise<std_msgs::Empty>(echo, 1, false);
    _last_ping = ros::Time::now().toSec();
}
void EchoClient::send_echo()
{
    echo_pub.publish(std_msgs::Empty());
}
bool EchoClient::ping_source_available()
{
    return (ros::Time::now().toSec() - _last_ping) < 0.5;
}
void EchoClient::ping_cb(const std_msgs::EmptyConstPtr &msg)
{
    _last_ping = ros::Time::now().toSec();
}