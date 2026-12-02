#ifndef DERIVATIVE_H_
#define DERIVATIVE_H_

#include <ros/ros.h>
#include <numeric>

class DerivativeCompute
{
public:
    DerivativeCompute() {}
    ~DerivativeCompute() {}

    double computeDerivative(double error, double now);
    void clearBuffer();

private:
    std::vector<double> m_derivative_time_buffer;
    std::vector<double> m_derivative_buffer;
};

#endif