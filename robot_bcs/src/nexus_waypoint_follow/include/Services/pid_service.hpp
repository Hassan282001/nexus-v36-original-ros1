#pragma once
#include <ros/ros.h>
#include <optional>
#include "navigation_tools.hpp"
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <std_msgs/Empty.h>
class PidService
{
public:
    PidService(ros::NodeHandle &nh, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr);
    ~PidService();
    bool set_enum(ROBOT_POSITION pos, ERROR_EVALUATION err);
    void add_cte(double cte, double time_buffer, std::pair<double, double> start, std::pair<double, double> end);
    void add_angle(double angle, double time, std::pair<double, double> start, std::pair<double, double> end);
    double pid_evaluation();
    void clear_buffer();
    void set_reconfig(std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr);

private:
    void publish_pid(double p, double i, double d);
    std::optional<double> get_derivative();
    std::optional<double> compute_derivative(double max_buffer_size, double min_buffer_size);
    void pCb(double v);
    void iCb(double v);
    void dCb(double v);
    void pangCb(double v);
    void iangCb(double v);
    void dangCb(double v);
    void reset_cb(const std_msgs::Empty &msg);

    ROBOT_POSITION _current_pos_evaluation;
    ERROR_EVALUATION _current_error_evaluation;
    std::vector<double> _error_buffer;
    std::vector<double> _time_buffer;
    double _last_pid_evaluation = 0;
    double _angle_max_buffer_size = 2.0;
    double _angle_min_buffer_size = 0.5;
    double _cte_max_buffer_size = 20.0;
    double _cte_min_buffer_size = 1.0;
    double _i_err = 0.0;
    double _p = 0.02, _i = 0.002, _d = 1.8, _p_ang = 0.30, _i_ang = 0.0, _d_ang = 0.08;
    ros::Subscriber _reset_pid_cb;
    ros::Publisher _p_pub;
    ros::Publisher _i_pub;
    ros::Publisher _d_pub;
};
