#include "Services/pid_service.hpp"
#include <std_msgs/Float64.h>

PidService::PidService(ros::NodeHandle &nh, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr)
{
    nh.param<double>("p", _p, 2.0);
    nh.param<double>("i", _i, 0.025);
    nh.param<double>("d", _d, 2.0);
    nh.param<double>("p_ang", _p_ang, 0.30);
    nh.param<double>("i_ang", _i_ang, 0.0);
    nh.param<double>("d_ang", _d_ang, 0.08);

    _reset_pid_cb = nh.subscribe("/nexus/wheel_transition_completed", 1, &PidService::reset_cb, this);

    ddr->registerVariable<double>("p", _p, boost::bind(&PidService::pCb, this, _1), "p", 0.01, 5.0);
    ddr->registerVariable<double>("i", _i, boost::bind(&PidService::iCb, this, _1), "i", 0.0, 5.0);
    ddr->registerVariable<double>("d", _d, boost::bind(&PidService::dCb, this, _1), "d", 0.0, 30.0);

    ddr->registerVariable<double>("p_ang", _p_ang, boost::bind(&PidService::pangCb, this, _1), "pang", 0.01, 1.0);
    ddr->registerVariable<double>("i_ang", _i_ang, boost::bind(&PidService::iangCb, this, _1), "iang", 0.0, 1.0);
    ddr->registerVariable<double>("d_ang", _d_ang, boost::bind(&PidService::dangCb, this, _1), "dang", 0.0, 1.0);

    _p_pub = nh.advertise<std_msgs::Float64>("waypoint_follow/p_err", 1);
    _i_pub = nh.advertise<std_msgs::Float64>("waypoint_follow/i_err", 1);
    _d_pub = nh.advertise<std_msgs::Float64>("waypoint_follow/d_err", 1);
}

PidService::~PidService() {}

void PidService::clear_buffer()
{
    _time_buffer.clear();
    _error_buffer.clear();
    _i_err = 0;
}

void PidService::add_angle(double angle, double time, std::pair<double, double> start, std::pair<double, double> end)
{
    this->_error_buffer.push_back(angle);
    this->_time_buffer.push_back(time);
}

void PidService::add_cte(double cte, double time, std::pair<double, double> start, std::pair<double, double> end)
{
    this->_error_buffer.push_back(cte);
    this->_time_buffer.push_back(time);
}

std::optional<double> PidService::get_derivative()
{
    if (_current_error_evaluation == ANGULAR)
    {
        return compute_derivative(_angle_max_buffer_size, _angle_min_buffer_size);
    }

    if (_current_error_evaluation == LINEAR)
    {
        return compute_derivative(_cte_max_buffer_size, _cte_min_buffer_size);
    }
    return {};
}

std::optional<double> PidService::compute_derivative(double max_buffer_size, double min_buffer_size)
{
    if (_time_buffer.empty())
    {
        return {};
    }

    double dt = _time_buffer.back() - _time_buffer.front();
    double trimmed_dt = NavigationTools::trim_buffer(_error_buffer, _time_buffer, max_buffer_size);
    bool trimmed = dt > trimmed_dt;

    if (trimmed && trimmed_dt < min_buffer_size)
    {
        ROS_WARN("after trimming time buffer, time period is less than 0.5, indicating infrequent updates");
        return {};
    }

    if (dt > min_buffer_size)
    {
        return NavigationTools::evaluate_derivative(_error_buffer, _time_buffer);
    }
    else
    {
        return {};
    }
}

bool PidService::set_enum(ROBOT_POSITION pos, ERROR_EVALUATION err)
{
    bool is_same = pos == _current_pos_evaluation && err == _current_error_evaluation;
    if (!is_same)
    {
        this->_error_buffer.clear();
        this->_time_buffer.clear();
        _i_err = 0;
    }

    this->_current_error_evaluation = err;
    this->_current_pos_evaluation = pos;

    return is_same;
}

double PidService::pid_evaluation()
{
    if (_error_buffer.empty() || _time_buffer.empty())
    {
        return 0.0;
    }
    double p = _current_error_evaluation == LINEAR ? _p : _p_ang;
    double i = _current_error_evaluation == LINEAR ? _i : _i_ang;
    double d = _current_error_evaluation == LINEAR ? _d : _d_ang;

    p *= _error_buffer.back();
    double now = ros::Time::now().toSec();
    double elapse = now - _last_pid_evaluation;
    _last_pid_evaluation = now;
    if (elapse < 0.3)
    {
        _i_err += _error_buffer.back() * (elapse);
        _i_err = std::clamp(_i_err, -2.0, 2.0);
    }

    auto derivative = get_derivative();
    publish_pid(_error_buffer.back(), _i_err, derivative.value_or(0.0));
    return derivative.has_value() ? (p + i * _i_err + d * derivative.value()) : p;
}

void PidService::publish_pid(double p, double i, double d)
{
    std_msgs::Float64 msg;
    msg.data = p;
    _p_pub.publish(msg);
    msg.data = i;
    _i_pub.publish(msg);
    msg.data = d;
    _d_pub.publish(msg);
}

void PidService::pCb(double v)
{
    _p = v;
}
void PidService::iCb(double v)
{
    _i = v;
}
void PidService::dCb(double v)
{
    _d = v;
}
void PidService::pangCb(double v)
{
    _p_ang = v;
}
void PidService::iangCb(double v)
{
    _i_ang = v;
}
void PidService::dangCb(double v)
{
    _d_ang = v;
}

void PidService::reset_cb(const std_msgs::Empty &msg)
{
    clear_buffer();
}