#include "velocity_buffer.h"

VelocityBuffer::VelocityBuffer(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{
    m_pnh.param<double>("buffer_time_size", m_buffer_time_size, 2.0);
}

void VelocityBuffer::pushVelocity(const nav_msgs::Odometry &msg)
{

    if (!(m_velocity_buffer.size()))
    {
        m_velocity_buffer.push_back(msg);
        return;
    }

    assert(msg.header.stamp > m_velocity_buffer.back().header.stamp);

    m_velocity_buffer.push_back(msg);

    double init_time = m_velocity_buffer.front().header.stamp.toSec();
    double curr_time = m_velocity_buffer.back().header.stamp.toSec();
    double dt = curr_time - init_time;

    while (dt > m_buffer_time_size)
    {
        m_velocity_buffer.erase(m_velocity_buffer.begin());
        init_time = m_velocity_buffer.front().header.stamp.toSec();
        dt = curr_time - init_time;
    }
}

void VelocityBuffer::getAverage(const int &indx1, const int &indx2, double r)
{
    double v_lin_x = 0;
    double v_lin_y = 0;
    double v_lin_z = 0;
    double v_ang_x = 0;
    double v_ang_y = 0;
    double v_ang_z = 0;

    int s = m_velocity_buffer.size();

    assert(indx2 > indx1);

    assert(indx1 < s);
    assert(indx1 >= 0);

    assert(indx2 < s);
    assert(indx2 > 0);

    assert(r >= 0 && r <= 1);

    double w = 0;
    for (int i = indx1; i < s; i++)
    {
        double a = 1;
        if (i == indx1)
        {
            a = 1 - r;
        }
        else if (i == indx2)
        {
            a = r;
        }

        v_lin_x += a * m_velocity_buffer[i].twist.twist.linear.x;
        v_lin_y += a * m_velocity_buffer[i].twist.twist.linear.y;
        v_lin_z += a * m_velocity_buffer[i].twist.twist.linear.z;

        v_ang_x += a * m_velocity_buffer[i].twist.twist.angular.x;
        v_ang_y += a * m_velocity_buffer[i].twist.twist.angular.y;
        v_ang_z += a * m_velocity_buffer[i].twist.twist.angular.z;

        w += a;
    }

    m_v_lin_x = std::make_optional<double>(v_lin_x / w);
    m_v_lin_y = std::make_optional<double>(v_lin_y / w);
    m_v_lin_z = std::make_optional<double>(v_lin_z / w);
    m_v_ang_x = std::make_optional<double>(v_ang_x / w);
    m_v_ang_y = std::make_optional<double>(v_ang_y / w);
    m_v_ang_z = std::make_optional<double>(v_ang_z / w);
}

bool VelocityBuffer::queryVelocity(const double &t)
{

    if (!m_velocity_buffer.size())
    {
        ROS_ERROR("VelocityBuffer::queryVelocity: velocity buffer is empty");
        return false;
    }

    if (m_velocity_buffer.size() == 1)
    {
        ROS_ERROR("VelocityBuffer::queryVelocity: velocity buffer only has one element!");
        return false;
    }

    int idx1 = -1;
    int idx2 = -1;
    double r;
    bool found = false;
    for (int i = 0; i < m_velocity_buffer.size() - 1; i++)
    {
        if (m_velocity_buffer[i].header.stamp.toSec() <= t && m_velocity_buffer[i + 1].header.stamp.toSec() >= t)
        {
            idx1 = i;
            idx2 = i + 1;
            r = (t - m_velocity_buffer[i].header.stamp.toSec()) / (m_velocity_buffer[i + 1].header.stamp.toSec() - m_velocity_buffer[i].header.stamp.toSec());
            found = true;
            break;
        }
    }

    if (!found)
    {
        ROS_ERROR("VelocityBuffer::queryVelocity: querying time is not in between two buffer values");
        ;
        return false;
    }

    getAverage(idx1, idx2, r);
    return true;
}

const double &VelocityBuffer::getLinX()
{
    assert(m_v_lin_x.has_value());
    return m_v_lin_x.value();
}

const double &VelocityBuffer::getLinY()
{
    assert(m_v_lin_y.has_value());
    return m_v_lin_y.value();
}

const double &VelocityBuffer::getLinZ()
{
    assert(m_v_lin_z.has_value());
    return m_v_lin_z.value();
}

const double &VelocityBuffer::getAngX()
{
    assert(m_v_ang_x.has_value());
    return m_v_ang_x.value();
}

const double &VelocityBuffer::getAngY()
{
    assert(m_v_ang_y.has_value());
    return m_v_ang_y.value();
}

const double &VelocityBuffer::getAngZ()
{
    assert(m_v_ang_z.has_value());
    return m_v_ang_z.value();
}