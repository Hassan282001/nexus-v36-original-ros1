#pragma once
#include <vector>
#include <optional>

class GradientService
{
public:
    GradientService();
    ~GradientService();
    std::optional<double> get_gradient(double data, double time);
    void clear_buffer();

private:
    std::vector<double> _data_buffer;
    std::vector<double> _time_buffer;
};