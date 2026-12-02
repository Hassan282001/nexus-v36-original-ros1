#pragma once
#include "geometry.h"
#include <numeric>

enum ROBOT_POSITION
{
    FRONT,
    CENTER,
    BACK
};

enum ERROR_EVALUATION
{
    ANGULAR,
    LINEAR,
};

enum ERROR_TYPE
{
    ANGLE,
    CROSS_TRACK_ERROR
};

enum SAFETY_STATE
{
    OUTSIDE_SAFETY_MESURE,
    RESTRICTED_ZONE,
    SAFETY_ZONE,
};

class NavigationTools
{
public:
    static const double evaluate_angle(double yaw, std::pair<double, double> start, std::pair<double, double> end);
    static const std::pair<std::pair<double, double>, std::pair<double, double>> offset_segment(double offset, std::pair<double, double> start, std::pair<double, double> end);
    static const double evaluate_cross_track_error(std::pair<double, double> pos, std::pair<double, double> start, std::pair<double, double> end);
    static const double get_normalize_completion(std::pair<double, double> pos, std::pair<double, double> start, std::pair<double, double> end);
    static const double trim_buffer(std::vector<double> &data_buffer, std::vector<double> &time_buffer, double max_delta_time);
    static const std::optional<double> evaluate_derivative(std::vector<double> &data_buffer, std::vector<double> &time_buffer);
};