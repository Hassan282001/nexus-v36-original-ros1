#include "Controller/navigation_controller.hpp"
#include <tf/transform_datatypes.h>
#include <std_msgs/Float64.h>
// #include "geometry.h"

NavigationController::NavigationController(ros::NodeHandle &nh,
                                           std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &pid_ddr,
                                           std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &nav_ddr,
                                           std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &thr_ddr)
{
    _pos_services.push_back(std::make_unique<PositionService>(nh, "odom_topic_front"));
    _pos_services.push_back(std::make_unique<PositionService>(nh, "odom_topic"));
    _pos_services.push_back(std::make_unique<PositionService>(nh, "odom_topic_back"));

    _map_service = std::make_unique<MapService>(nh, nav_ddr);
    _speed_service = std::make_unique<SpeedService>(nh, nav_ddr);
    _pid_service = std::make_unique<PidService>(nh, pid_ddr);
    _visualization_service = std::make_unique<VisualizationService>(nh);
    _safety_zone_service = std::make_unique<SafetyZoneService>(nh, thr_ddr, nav_ddr);
    _gradient_service = std::make_unique<GradientService>();

    _cte_pub = nh.advertise<std_msgs::Float64>("waypoint_follow/cross_track_error", 1);
    _angle_pub = nh.advertise<std_msgs::Float64>("waypoint_follow/robot_angle_path", 1);
    _roll_pub = nh.advertise<std_msgs::Float64>("waypoint_follow/roll", 1);
}
NavigationController::~NavigationController() {}

bool NavigationController::is_navigation_ready()
{
    bool timestamp_valide = is_timestamp_valid(1.0);
    bool map_init = _map_service->is_map_initialize();
    if (timestamp_valide && !map_init && _map_service->is_map_available())
    {
        auto pos = _pos_services[CENTER]->get_position();
        double yaw = _pos_services[CENTER]->get_yaw();
        auto safety_state = _safety_zone_service->get_safety_state(pos);
        _map_service->initialise_segment(pos, yaw, safety_state);
        map_init = true;
    }

    return timestamp_valide && map_init;
}
double NavigationController::get_linear_speed(bool reverse)
{
    auto position = _pos_services[CENTER]->get_position();
    auto [segment_start, segment_end] = _map_service->get_segment();
    const double segment_length = Geometry::compute_distance(segment_start, segment_end);
    const double robot_progress = NavigationTools::get_normalize_completion(position, segment_start, segment_end) * segment_length;
    const double distance = segment_length - robot_progress;
    bool slow_exit = !(_map_service->is_in_row() && !_map_service->is_previous_segment_on_crop());
    return _speed_service->get_speed(!reverse && _map_service->is_on_crop(), slow_exit, distance);
}
bool NavigationController::is_timestamp_valid(double dt)
{
    const double now = ros::Time::now().toSec();
    const bool is_valid_timestamp_front = (now - _pos_services[FRONT]->get_timestamp_sec()) < dt;
    const bool is_valid_timestamp_center = (now - _pos_services[CENTER]->get_timestamp_sec()) < dt;
    const bool is_valid_timestamp_back = (now - _pos_services[BACK]->get_timestamp_sec()) < dt;
    return is_valid_timestamp_front && is_valid_timestamp_center && is_valid_timestamp_back;
}

double NavigationController::get_error(ROBOT_POSITION pos, ERROR_TYPE err)
{
    const auto [segment_start, segment_end] = _map_service->get_segment();
    const double angle = NavigationTools::evaluate_angle(_pos_services[pos]->get_yaw(), segment_start, segment_end);
    const double cte = NavigationTools::evaluate_cross_track_error(_pos_services[pos]->get_position(), segment_start, segment_end);
    const double roll = _pos_services[CENTER]->get_roll();

    std_msgs::Float64 msg;
    msg.data = cte;
    _cte_pub.publish(msg);
    msg.data = angle;
    _angle_pub.publish(msg);
    msg.data = roll;
    _roll_pub.publish(msg);

    if (err == ERROR_TYPE::ANGLE)
    {
        return angle;
    }
    else if (err == ERROR_TYPE::CROSS_TRACK_ERROR)
    {
        return cte;
    }

    return 0.0;
}

double NavigationController::get_pid_correction(ROBOT_POSITION position, ERROR_EVALUATION error_evaluation, ERROR_TYPE error_type)
{
    auto [segment_start, segment_end] = _map_service->get_segment();
    bool is_same = _pid_service->set_enum(position, error_evaluation);

    if (error_type == ANGLE)
    {
        const double angle = NavigationTools::evaluate_angle(_pos_services[CENTER]->get_yaw(), segment_start, segment_end);
        _pid_service->add_angle(angle, ros::Time::now().toSec(), segment_start, segment_end);
    }
    else if (error_type == CROSS_TRACK_ERROR)
    {
        const double cte = NavigationTools::evaluate_cross_track_error(_pos_services[position]->get_position(), segment_start, segment_end);
        _pid_service->add_cte(cte, ros::Time::now().toSec(), segment_start, segment_end);
    }

    return _pid_service->pid_evaluation();
}

void NavigationController::set_navigation_task(std::vector<int> target)
{
    _map_service->set_task(target);
    init_segment();
}

void NavigationController::init_segment()
{
    if (!is_timestamp_valid(1.0))
        return;
    auto position = _pos_services[CENTER]->get_position();
    auto yaw = _pos_services[CENTER]->get_yaw();
    auto safety_state = _safety_zone_service->get_safety_state(position);
    _map_service->initialise_segment(position, yaw, safety_state);
    reset_buffer();
}

void NavigationController::set_map(int extension_distance, const std::vector<nav_msgs::Path> &paths)
{
    std::vector<std::vector<std::pair<double, double>>> vector_paths;
    for (auto &p : paths)
    {
        std::vector<std::pair<double, double>> path;
        for (auto &pose : p.poses)
        {
            path.push_back({pose.pose.position.x, pose.pose.position.y});
        }
        vector_paths.push_back(path);
    }
    _map_service->set_map(extension_distance, vector_paths);
    auto map = _map_service->get_map();
    _safety_zone_service->set_safety_zone(map);
    _visualization_service->visualize_map(map);
}
int NavigationController::get_row_information()
{
    if (!_map_service->is_map_initialize() || !is_timestamp_valid(1.0))
    {
        return -1;
    }
    return _map_service->get_row_id();
}

void NavigationController::reset_buffer()
{
    _pid_service->clear_buffer();
    _gradient_service->clear_buffer();
}

bool NavigationController::is_segment_complete_reverse(double distance_threshold)
{
    bool is_on_crop = _map_service->is_on_crop();
    auto position = _pos_services[CENTER]->get_position();
    auto [segment_start, segment_end] = _map_service->get_segment();

    if (is_on_crop)
    {
        bool is_complete = NavigationTools::get_normalize_completion(position, segment_end, segment_start) >= 1.0;
        if (is_complete)
        {
            _map_service->set_previous_segment();
        }
        return false;
    }

    double distance = Geometry::compute_distance(position, segment_start);
    std::optional<double> gradient = _gradient_service->get_gradient(distance, ros::Time::now().toSec());
    bool slow_exit = !(_map_service->is_in_row() && !_map_service->is_previous_segment_on_crop());
    double speed = _speed_service->get_speed(_map_service->is_on_crop(), slow_exit, distance);
    bool completed = (distance < distance_threshold || (gradient.has_value() && (gradient.value() > (speed * 0.8))));
    if (completed)
    {
        _gradient_service->clear_buffer();
        _map_service->set_previous_segment();
    }

    return completed;
}
bool NavigationController::is_segment_complete(double distance_threshold)
{
    bool is_on_crop = _map_service->is_on_crop();
    auto position = _pos_services[CENTER]->get_position();
    auto [segment_start, segment_end] = _map_service->get_segment();

    if (is_on_crop)
    {
        bool is_complete = NavigationTools::get_normalize_completion(position, segment_start, segment_end) >= 1.0;
        if (is_complete)
            _map_service->set_next_segment();
        return is_complete;
    }

    double distance = Geometry::compute_distance(position, segment_end);
    std::optional<double> gradient = _gradient_service->get_gradient(distance, ros::Time::now().toSec());
    bool slow_exit = !(_map_service->is_in_row() && !_map_service->is_previous_segment_on_crop());
    double speed = _speed_service->get_speed(_map_service->is_on_crop(), slow_exit, distance);
    bool completed = (distance < distance_threshold || (gradient.has_value() && (gradient.value() > (speed * 0.8))));
    if (completed)
    {
        _gradient_service->clear_buffer();
        _map_service->set_next_segment();
    }

    return completed;
}

bool NavigationController::is_task_complete()
{
    auto position = _pos_services[CENTER]->get_position();
    double distance = _map_service->distance_to_closest_end_of_row(position);
    bool in_range_to_end = distance < 0.3;
    bool complete = _map_service->is_map_complete() && (!_map_service->is_in_row() || in_range_to_end);
    if (complete)
        _map_service->clear();
    return complete;
}

bool NavigationController::should_align(double max_angle)
{
    if (_map_service->is_on_crop() || _map_service->is_previous_segment_on_crop())
    {
        return false;
    }

    auto position = _pos_services[CENTER]->get_position();
    auto safety_state = _safety_zone_service->get_safety_state(position);
    if (safety_state != SAFETY_STATE::SAFETY_ZONE)
    {
        return false;
    }
    auto [segment_start, segment_end] = _map_service->get_segment();
    auto [start_x, start_y] = segment_start;

    double yaw = _pos_services[CENTER]->get_yaw();
    double angle = Geometry::get_angle(segment_start, segment_end, yaw);
    if (abs(angle) < max_angle)
    {
        return false;
    }
    return true;
}
bool NavigationController::is_over_crop()
{
    return _map_service->is_on_crop();
}

bool NavigationController::is_safe_to_navigate()
{
    auto xy = _pos_services[CENTER]->get_position();
    auto safety_state = _safety_zone_service->get_safety_state(xy);
    return safety_state == SAFETY_STATE::SAFETY_ZONE || safety_state == SAFETY_STATE::RESTRICTED_ZONE;
}
bool NavigationController::is_safe_to_rotate()
{
    auto xy = _pos_services[CENTER]->get_position();
    auto safety_state = _safety_zone_service->get_safety_state(xy);
    return safety_state == SAFETY_STATE::SAFETY_ZONE;
}

std::string NavigationController::print_state()
{
    auto [segment_start, segment_end] = _map_service->get_segment();
    auto [start_x, start_y] = segment_start;
    auto [end_x, end_y] = segment_end;
    std::stringstream ss;
    ss << "Navigation Controller"
       << "\n - Cross track error : "
       << "\t Front: " << this->get_error(FRONT, CROSS_TRACK_ERROR) << "\t Center: " << this->get_error(CENTER, CROSS_TRACK_ERROR) << "\t Back:" << this->get_error(BACK, CROSS_TRACK_ERROR) << "\n - Angle : " << this->get_error(CENTER, ANGLE) << "\n - Row index : " << _map_service->get_row_id() << "\t - Position state: " << (_map_service->is_on_crop() ? "is_on_crop" : (_map_service->is_in_row() ? "is_in_row" : "outside of row")) << "\n Segment start: " << segment_start.first << ", " << segment_start.second << "\t Segment end : " << segment_end.first << ", " << segment_end.second;
    return ss.str();
}
void NavigationController::reset_offset()
{
    _map_service->reset_offset();
}

bool NavigationController::is_in_row()
{
    return _map_service->is_map_initialize() ? _map_service->is_in_row() : false;
}