#pragma once
#include <ros/ros.h>
#include <optional>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include "Services/pid_service.hpp"
#include "Services/map_service.hpp"
#include "Services/position_service.hpp"
#include "Services/gradient_service.hpp"
#include "Services/speed_service.hpp"
#include "Services/visualization_service.hpp"
#include "Services/safety_zone_service.hpp"

class NavigationController
{
public:
    NavigationController(ros::NodeHandle &nh,
                         std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &pid_ddr,
                         std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &nav_ddr,
                         std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &thr_ddr);
    ~NavigationController();

    void init_segment();
    bool is_navigation_ready();
    double get_pid_correction(ROBOT_POSITION pos, ERROR_EVALUATION error, ERROR_TYPE err_type);
    void set_map(int extension_distance, const std::vector<nav_msgs::Path> &map);
    int get_row_information();
    double get_error(ROBOT_POSITION pos, ERROR_TYPE error);
    void set_navigation_task(std::vector<int> target_row);
    double get_linear_speed(bool reverse);

    bool is_segment_complete_reverse(double distance_threshold = 0.05);
    bool is_segment_complete(double distance_threshold = 0.05);
    bool is_task_complete();
    bool should_align(double max_angle);
    bool is_over_crop();
    bool is_in_row();

    bool is_safe_to_navigate();
    bool is_safe_to_rotate();
    std::string print_state();
    void reset_offset();
    void reset_buffer();
    bool is_timestamp_valid(double dt);

private:
    std::unique_ptr<PidService> _pid_service;
    std::unique_ptr<SpeedService> _speed_service;
    std::unique_ptr<MapService> _map_service;
    std::unique_ptr<SafetyZoneService> _safety_zone_service;
    std::unique_ptr<GradientService> _gradient_service;
    std::unique_ptr<VisualizationService> _visualization_service;

    std::vector<std::unique_ptr<PositionService>> _pos_services;

    ros::Publisher _cte_pub;
    ros::Publisher _angle_pub;
    ros::Publisher _roll_pub;
};
