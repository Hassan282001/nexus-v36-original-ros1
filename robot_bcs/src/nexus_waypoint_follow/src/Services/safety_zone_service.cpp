#include "../../include/Services/safety_zone_service.hpp"
#include <limits.h>

SafetyZoneService::SafetyZoneService(bool enable_zone_check)
{
    _enable_zone_check = enable_zone_check;
}
SafetyZoneService::SafetyZoneService(ros::NodeHandle &nh, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &nav_ddr)
{
    nav_ddr->registerVariable<bool>("enable_zone_check", _enable_zone_check, boost::bind(&SafetyZoneService::enable_zone_check_cb, this, _1), "enable_zone_check");
    ddr->registerVariable<double>("safety_radius", _safety_radius, boost::bind(&SafetyZoneService::safety_radius_cb, this, _1), "safety_radius", 1.0, 10.0);
    ddr->registerVariable<double>("restricted_width", _restricted_width, boost::bind(&SafetyZoneService::restricted_width_cb, this, _1), "restricted_width", 0.05, 1.0);
    ddr->registerVariable<double>("restricted_length", _restricted_length, boost::bind(&SafetyZoneService::restricted_length_cb, this, _1), "restricted_length", 0.05, 3.0);
}
SafetyZoneService::~SafetyZoneService() {}

void SafetyZoneService::set_safety_zone(std::vector<std::vector<std::pair<double, double>>> map)
{
    _map = map;
    _extension_distance = Geometry::compute_distance(map[0].front(), map[0][1]);
}

SAFETY_STATE SafetyZoneService::get_safety_state(std::pair<double, double> position)
{
    validate_restricted_length();
    if (check_restricted_zone(position))
    {
        return SAFETY_STATE::RESTRICTED_ZONE;
    }
    if (check_safety_zone(position))
    {
        return SAFETY_STATE::SAFETY_ZONE;
    }
    return _enable_zone_check ? SAFETY_STATE::OUTSIDE_SAFETY_MESURE : SAFETY_STATE::SAFETY_ZONE;
}

bool SafetyZoneService::check_restricted_zone(std::pair<double, double> position)
{
    double min_cte = std::numeric_limits<double>::max();
    std::pair<double, double> start;
    std::pair<double, double> end;
    for (auto &path : _map)
    {
        auto t_start = path[1];
        auto t_end = path[path.size() - 2];
        double cross_track_error = NavigationTools::evaluate_cross_track_error(position, t_start, t_end);
        if (abs(cross_track_error) < abs(min_cte))
        {
            min_cte = cross_track_error;
            start = path[0];
            end = path[path.size() - 1];
        }
    }
    if (abs(min_cte) > _restricted_width)
    {
        return false;
    }
    const double completion = NavigationTools::get_normalize_completion(position, start, end);
    if (completion <= 0.0 || completion >= 1.0)
    {
        return false;
    }
    const double path_length = Geometry::compute_distance(start, end);
    const double distance = completion * path_length;
    const double min_distance = std::min(distance, path_length - distance);
    return min_distance > (_extension_distance - _restricted_length);
}

bool SafetyZoneService::check_safety_zone(std::pair<double, double> position)
{
    double min_radius = std::numeric_limits<double>::max();
    std::pair<double, double> start;
    std::pair<double, double> end;
    for (auto &path : _map)
    {
        auto t_start = path[0];
        auto t_end = path[path.size() - 1];
        double distance = Geometry::compute_distance(position, t_start);
        if (distance < min_radius)
        {
            min_radius = distance;
            start = t_start;
            end = t_end;
        }
        distance = Geometry::compute_distance(position, t_end);
        if (distance < min_radius)
        {
            min_radius = distance;
            start = t_start;
            end = t_end;
        }
    }

    if (min_radius > _safety_radius)
    {
        return false;
    }

    double completion = NavigationTools::get_normalize_completion(position, start, end);
    if (completion > 1.0 || completion < 0.0)
    {
        return true;
    }

    double path_length = Geometry::compute_distance(start, end);
    double distance = completion * path_length;

    double min_distance = std::min(distance, path_length - distance);

    return min_distance < _extension_distance - _restricted_length;
}
void SafetyZoneService::restricted_length_cb(double value)
{
    _restricted_length = value;
}
void SafetyZoneService::restricted_width_cb(double value)
{
    _restricted_width = value;
}
void SafetyZoneService::safety_radius_cb(double value)
{
    _safety_radius = value;
}
void SafetyZoneService::validate_restricted_length()
{
    if (_map.empty())
        return;
    if (_restricted_length > _extension_distance - 0.5)
    {
        _restricted_length = std::clamp(_restricted_length, 0.5, _extension_distance - 0.5);
    }
}
void SafetyZoneService::enable_zone_check_cb(bool v)
{
    _enable_zone_check = v;
}