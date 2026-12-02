#include "Services/speed_service.hpp"

SpeedService::SpeedService() {}
SpeedService::SpeedService(ros::NodeHandle &nh, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr)
{
    _velocity_sub = nh.subscribe("waypoint_follow_input_vel", 1, &SpeedService::velocity_cb, this);
    ddr->registerVariable<double>("linear_speed", _linear_speed, boost::bind(&SpeedService::linear_cb, this, _1), "linear_speed", 0.05, 0.4);
    ddr->registerVariable<double>("linear_overcrop_speed", _linear_speed_overcrop, boost::bind(&SpeedService::linear_overcrop_cb, this, _1), "linear_overcrop_speed", 0.05, 0.4);
}

double SpeedService::get_speed(bool overcrop, bool slow_exit, double distance)
{
    double speed = overcrop ? _linear_speed_overcrop : _linear_speed;
    if (!slow_exit || distance > 1)
    {
        return speed;
    }

    double dv = distance;
    double value = std::clamp(speed * dv, 0.05, speed);
    return value;
}

void SpeedService::velocity_cb(const geometry_msgs::Twist &msg) { _linear_speed_overcrop = msg.linear.x; }
void SpeedService::linear_cb(double value) { _linear_speed = value; }
void SpeedService::linear_overcrop_cb(double value) { _linear_speed_overcrop = value; }