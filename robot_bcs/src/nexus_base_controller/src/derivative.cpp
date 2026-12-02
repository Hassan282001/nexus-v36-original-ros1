#include "derivative.h"

void DerivativeCompute::clearBuffer()
{
    m_derivative_time_buffer.clear();
    m_derivative_buffer.clear();
}

double DerivativeCompute::computeDerivative(double error, double now)
{
    if (!m_derivative_time_buffer.size())
    {
        m_derivative_time_buffer.push_back(now);
        m_derivative_buffer.push_back(error);

        return std::nan("");
    }

    m_derivative_time_buffer.push_back(now);
    m_derivative_buffer.push_back(error);

    double dt = m_derivative_time_buffer.back() - m_derivative_time_buffer.front();

    bool trimmed = false;
    while (dt > 1.5)
    {
        m_derivative_time_buffer.erase(m_derivative_time_buffer.begin());
        m_derivative_buffer.erase(m_derivative_buffer.begin());
        dt = m_derivative_time_buffer.back() - m_derivative_time_buffer.front();
        trimmed = true;
    }

    if (trimmed && (dt < 0.5))
    {
        ROS_WARN("[DerivativeCompute]: after trimming derivative time buffer, time period is less than 0.5, indicating infrequent updates");
        return std::nan("");
    }
    else if (dt >= 0.5)
    {

        double t_sum = std::accumulate(m_derivative_time_buffer.begin(), m_derivative_time_buffer.end(), 0.0);
        double t_mean = t_sum / m_derivative_time_buffer.size();

        double d_sum = std::accumulate(m_derivative_buffer.begin(), m_derivative_buffer.end(), 0.0);
        double d_mean = d_sum / m_derivative_buffer.size();

        std::vector<double> m_derivative_time_buffernormalized;
        for (const auto &element : m_derivative_time_buffer)
            m_derivative_time_buffernormalized.push_back(element - t_mean);

        std::vector<double> m_derivative_buffernormalized;
        for (const auto &element : m_derivative_buffer)
            m_derivative_buffernormalized.push_back(element - d_mean);

        std::vector<double> multiplicands;
        for (size_t i = 0; i < m_derivative_time_buffer.size(); i++)
        {
            multiplicands.push_back(m_derivative_time_buffernormalized[i] * m_derivative_buffernormalized[i]);
        }

        double numerator = std::accumulate(multiplicands.begin(), multiplicands.end(), 0.0);

        for (auto &element : m_derivative_time_buffernormalized)
            element = pow(element, 2.0);

        double denominator = std::accumulate(m_derivative_time_buffernormalized.begin(), m_derivative_time_buffernormalized.end(), 0.0);
        return numerator / denominator;
    }
    else
    {
        return std::nan("");
    }
}