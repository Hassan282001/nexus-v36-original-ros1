#include <ros/ros.h>
#include <optional>
#include <nav_msgs/Odometry.h>
#include <mutex>

class VelocityBuffer
{
public:
    VelocityBuffer(ros::NodeHandle &nh, ros::NodeHandle &pnh);

    void pushVelocity(const nav_msgs::Odometry &msg);
    void getAverage(const int &indx1, const int &indx2, double r);
    bool queryVelocity(const double &t);

    const double &getLinX();
    const double &getLinY();
    const double &getLinZ();

    const double &getAngX();
    const double &getAngY();
    const double &getAngZ();

    void setBufferTimeSize(const double &v)
    {
        assert(v > 0);
        m_buffer_time_size = v;
    }
    const double &getBufferTimeSize() { return m_buffer_time_size; }

    const std::vector<nav_msgs::Odometry> &accessVelocityBuffer() { return m_velocity_buffer; }

private:
    std::vector<nav_msgs::Odometry> m_velocity_buffer;
    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;
    std::mutex m_v_mutex;

    double m_buffer_time_size;

    std::optional<double> m_v_lin_x;
    std::optional<double> m_v_lin_y;
    std::optional<double> m_v_lin_z;
    std::optional<double> m_v_ang_x;
    std::optional<double> m_v_ang_y;
    std::optional<double> m_v_ang_z;
};