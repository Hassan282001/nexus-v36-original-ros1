#include <ros/ros.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include "Services/navigation_tools.hpp"

class SafetyZoneService
{
public:
    SafetyZoneService(bool enable_zone_check);
    SafetyZoneService(ros::NodeHandle &nh, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &nav_ddr);
    ~SafetyZoneService();

    void set_safety_zone(std::vector<std::vector<std::pair<double, double>>> map);
    SAFETY_STATE get_safety_state(std::pair<double, double> position);

private:
    bool check_restricted_zone(std::pair<double, double> position);
    bool check_safety_zone(std::pair<double, double> position);

    void safety_radius_cb(double value);
    void restricted_length_cb(double value);
    void restricted_width_cb(double value);
    void validate_restricted_length();
    void enable_zone_check_cb(bool v);
    double _safety_radius = 5.0;
    double _restricted_length = 1.5;
    double _restricted_width = 0.40;
    double _extension_distance = 0;
    bool _enable_zone_check = true;
    std::vector<std::vector<std::pair<double, double>>> _map;
};