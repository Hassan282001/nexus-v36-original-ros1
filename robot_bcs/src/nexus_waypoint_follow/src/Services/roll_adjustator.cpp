#include "Services/roll_adjustator.hpp"

RollAdjustator::RollAdjustator(ros::NodeHandle _nh)
{
    _roll_pub = _nh.advertise<std_msgs::Float64>("waypoint_follow/roll", 1);
}

RollAdjustator::RollAdjustator(ros::NodeHandle &_nh, double min_value)
{
    _min_eval = min_value;
    _roll_pub = _nh.advertise<std_msgs::Float64>("waypoint_follow/roll", 1);
}

RollAdjustator::~RollAdjustator()
{
}

geometry_msgs::Point32 RollAdjustator::evaluate(const geometry_msgs::Point32 &pos, const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2, const double roll, const double yaw)
{
    _roll_msg.data = roll;
    _roll_pub.publish(_roll_msg);

    if (abs(roll) < _min_eval)
    {
        return pos;
    }

    double diff = polar_to_cartesian_difference(roll);
    const bool aligned = is_aligned(yaw, p1, p2);
    const bool is_left = check_left(pos, p1, p2, yaw);

    if ((aligned == is_left) == (roll < 0))
    {
        diff *= -1;
    }
    return perpendicular_shift(pos, p1, p2, diff);
}

void RollAdjustator::set_wheel_to_center(double wheel_to_wheel_inch)
{
    _r = wheel_to_wheel_inch;
}

bool RollAdjustator::check_left(const geometry_msgs::Point32 &pos, const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2, double yaw)
{
    const double cross_p = (p2.x - p1.x) * (pos.y - p1.y) - (p2.y - p1.y) * (pos.x - p1.x);
    return cross_p > 0;
}

double RollAdjustator::polar_to_cartesian_difference(const double roll)
{
    return _r * cos(roll) - _r;
}

bool RollAdjustator::is_aligned(const double yaw, const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2)
{
    double dif = yaw - compute_heading(p1, p2);

    while (dif > M_PI)
    {
        dif -= M_PI * 2.0;
    }
    while (dif <= M_PI)
    {
        dif += M_PI * 2.0;
    }
    return abs(dif) <= M_PI / 2;
}

double RollAdjustator::compute_heading(const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2)
{
    const double dx = p2.x - p1.x;
    const double dy = p2.y - p1.y;
    return atan2(dy, dx);
}

geometry_msgs::Point32 RollAdjustator::perpendicular_shift(const geometry_msgs::Point32 &pos, const geometry_msgs::Point32 &p1, const geometry_msgs::Point32 &p2, const double difference)
{
    double dx = p2.x - p1.x;
    double dy = p2.y - p1.y;

    const double length = sqrt(dx * dx + dy * dy);
    dx /= length;
    dy /= length;

    double perp_dx = -dy;
    double perp_dy = dx;

    double towards_mid_dx = (p1.x + p2.x) / 2 - pos.x;
    double towards_mid_dy = (p1.y + p2.y) / 2 - pos.y;
    if ((towards_mid_dx * perp_dx + towards_mid_dy * perp_dy) < 0)
    {
        perp_dx = -perp_dx;
        perp_dy = -perp_dy;
    }

    geometry_msgs::Point32 shifted;
    shifted.x = pos.x + difference * perp_dx;
    shifted.y = pos.y + difference * perp_dy;

    return shifted;
}