#include "Services/navigation_tools.hpp"
#include <numeric>

const double NavigationTools::evaluate_angle(double yaw, std::pair<double, double> start, std::pair<double, double> end)
{
    return Geometry::get_angle(start, end, yaw);
}
const double NavigationTools::evaluate_cross_track_error(std::pair<double, double> pos, std::pair<double, double> start, std::pair<double, double> end)
{
    double dx = end.first - start.first;
    double dy = end.second - start.second;
    double drx = pos.first - start.first;
    double dry = pos.second - start.second;

    double cte = (dry * dx - drx * dy) / std::sqrt(dx * dx + dy * dy);

    return cte;
}
const double NavigationTools::get_normalize_completion(std::pair<double, double> pos, std::pair<double, double> start, std::pair<double, double> end)
{
    double dx = end.first - start.first;
    double dy = end.second - start.second;
    double drx = pos.first - start.first;
    double dry = pos.second - start.second;

    double u = (drx * dx + dry * dy) / (dx * dx + dy * dy);

    return u;
}
const double NavigationTools::trim_buffer(std::vector<double> &data_buffer, std::vector<double> &time_buffer, double max_delta_time)
{
    if (time_buffer.empty())
    {
        return 0.0;
    }
    double dt = time_buffer.back() - time_buffer.front();
    while (dt > max_delta_time)
    {
        time_buffer.erase(time_buffer.begin());
        data_buffer.erase(data_buffer.begin());
        dt = time_buffer.back() - time_buffer.front();
    }

    return dt;
}
const std::optional<double> NavigationTools::evaluate_derivative(std::vector<double> &data_buffer, std::vector<double> &time_buffer)
{
    if (time_buffer.empty())
    {
        return {};
    }
    int count = time_buffer.size();
    double t_mean = std::accumulate(time_buffer.begin(), time_buffer.end(), 0.0) / count;
    double d_mean = std::accumulate(data_buffer.begin(), data_buffer.end(), 0.0) / count;
    return (data_buffer.back() - d_mean) / (time_buffer.back() - t_mean);
}

const std::pair<std::pair<double, double>, std::pair<double, double>> NavigationTools::offset_segment(double offset, std::pair<double, double> start, std::pair<double, double> end)
{
    double dx = end.first - start.first;
    double dy = end.second - start.second;
    double length = std::sqrt(dx * dx + dy * dy);
    dx = -dx / length * offset;
    dy = dy / length * offset;
    std::pair<std::pair<double, double>, std::pair<double, double>> out =
        {{start.first + dy, start.second + dx}, {end.first + dy, end.second + dx}};
    return out;
}