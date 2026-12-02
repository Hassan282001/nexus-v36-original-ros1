#include "StateMachine/navigation_blackboard.hpp"

NavigationBlackBoard::NavigationBlackBoard(ros::NodeHandle &nh,
                                           std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &nav_ddr,
                                           std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &thr_ddr)
{
    nav_ddr->registerVariable<bool>("enable_path_tolerance", enable_path_tolerance, boost::bind(&NavigationBlackBoard::enable_path_tolerance_cb, this, _1), "enable_path_tolerance");
    thr_ddr->registerVariable<double>("orientation_tolerance", orientation_tolerance, boost::bind(&NavigationBlackBoard::orientation_tolerance_cb, this, _1), "orientation_tolerance", 0.01, 0.4);
    thr_ddr->registerVariable<double>("path_tolerance", path_tolerance, boost::bind(&NavigationBlackBoard::path_tolerance_cb, this, _1), "path_tolerance", 0.01, 0.4);
    thr_ddr->registerVariable<double>("angular_goal_threshold", angular_goal_threshold, boost::bind(&NavigationBlackBoard::angular_goal_threshold_cb, this, _1), "angular_goal_threshold", 0.01, 0.4);
    thr_ddr->registerVariable<double>("distance_goal_threshold", distance_goal_threshold, boost::bind(&NavigationBlackBoard::distance_goal_threshold_cb, this, _1), "distance_goal_threshold", 0.01, 0.4);
}
void NavigationBlackBoard::soft_clear()
{
    angular_velocity = 0.0;
    linear_velocity = 0.0;
    execution_status = NO_ERROR;
}
void NavigationBlackBoard::hard_clear()
{
    soft_clear();
    complete = false;
    reverse = false;
}
void NavigationBlackBoard::path_tolerance_cb(double v)
{
    path_tolerance = v;
}
void NavigationBlackBoard::orientation_tolerance_cb(double v)
{
    orientation_tolerance = v;
}
void NavigationBlackBoard::angular_goal_threshold_cb(double v)
{
    angular_goal_threshold = v;
}
void NavigationBlackBoard::distance_goal_threshold_cb(double v)
{
    distance_goal_threshold = v;
}
void NavigationBlackBoard::enable_path_tolerance_cb(bool v)
{
    enable_path_tolerance = v;
}