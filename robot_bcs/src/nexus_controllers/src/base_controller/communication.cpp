#include "controller.h"

void Controller::deltaCb(const geometry_msgs::PointConstPtr &msg)
{
    std::lock_guard<std::mutex> scoped_lock(m_delta_pose_lock);
    m_delta_pose = std::make_optional(*msg);
}

void Controller::odomCb(const nav_msgs::OdometryConstPtr &msg)
{
    std::lock_guard<std::mutex> scoped_lock(m_odom_lock);
    m_odom = std::make_optional(*msg);

    if (m_use_average_velocity_projection)
    {
        m_vx_average(m_odom->twist.twist.linear.x);
        m_vy_average(m_odom->twist.twist.linear.y);
        m_vz_average(m_odom->twist.twist.linear.z);

        m_vroll_average(m_odom->twist.twist.angular.x);
        m_vpitch_average(m_odom->twist.twist.angular.y);
        m_vyaw_average(m_odom->twist.twist.angular.z);
    }
    else if (m_use_velocity_buffer)
    {
        m_velocity_buffer->pushVelocity(*msg);
    }
}

/*Callback that contains the measurements (weeds/crops) as well as the robots pose, as outputted by SLAM*/
void Controller::overhead_measCB(const nexus_msgs::objectPoints::ConstPtr &weed_msg, const nexus_msgs::objectPoints::ConstPtr &crop_msg)
{

    {
        std::lock_guard<std::mutex> scoped_lock(m_overhead_measurement_lock);

        m_overhead_current_stamp = weed_msg->header.stamp;
        m_overhead_weed_measurements.boxes = weed_msg->boxes;
        m_overhead_crop_measurements.boxes = crop_msg->boxes;
    }
}
