#include "Services/position_service.hpp"
#include <tf/tf.h>

PositionService::PositionService(ros::NodeHandle &nh, std::string topic)
{
    _position_sub = nh.subscribe(topic, 1, &PositionService::position_CB, this);
}

PositionService::~PositionService() {}
std::pair<double, double> PositionService::get_position()
{
    return _position;
}

void PositionService::position_CB(const nav_msgs::OdometryConstPtr &msg)
{
    _last_rcv_sec = ros::Time::now().toSec();
    _position = {msg->pose.pose.position.x, msg->pose.pose.position.y};

    // from : https://answers.ros.org/question/50113/transform-quaternion/
    tf::Quaternion q(msg->pose.pose.orientation.x,
                     msg->pose.pose.orientation.y,
                     msg->pose.pose.orientation.z,
                     msg->pose.pose.orientation.w);

    tf::Matrix3x3 m(q);
    m.getEulerYPR(_yaw, _pitch, _roll);
}

double PositionService::get_yaw()
{
    return _yaw;
}

double PositionService::get_roll()
{
    return _roll;
}

double PositionService::get_timestamp_sec()
{
    return _last_rcv_sec;
}
