#include "Services/gradient_service.hpp"
#include "Services/navigation_tools.hpp"

GradientService::GradientService() {}
GradientService::~GradientService() {}
std::optional<double> GradientService::get_gradient(double data, double time)
{
    _data_buffer.push_back(data);
    _time_buffer.push_back(time);

    double dt = NavigationTools::trim_buffer(_data_buffer, _time_buffer, 2.0);
    if (dt < 0.5)
        return {};

    return NavigationTools::evaluate_derivative(_data_buffer, _time_buffer);
}
void GradientService::clear_buffer()
{
    _data_buffer.clear();
    _time_buffer.clear();
}