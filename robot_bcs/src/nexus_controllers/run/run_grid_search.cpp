
#include <ros/ros.h>
#include "codian_manager.h"
#include "grid_search.h"

int main(int argc, char ** argv)
{
    ros::init(argc, argv, "run_grid_search");
    ros::NodeHandle m_pnh("~");

    std::string m_delta_frame_name;
    m_pnh.param<std::string>("delta_frame_name", m_delta_frame_name, "left_delta_base_frame");

    tf::StampedTransform m_rotation_only;

    tf::Vector3 m_delta_zero_twist_vector;

    tf::TransformListener m_listener;

    tf::StampedTransform transform;
    try
    {
        m_listener.waitForTransform("base_footprint", m_delta_frame_name,
                                    ros::Time(0), ros::Duration(3));
        m_listener.lookupTransform("base_footprint", m_delta_frame_name,
                                    ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
        ROS_ERROR("[CodianManager]: %s", ex.what());
    }

    m_rotation_only.setOrigin(tf::Vector3(0, 0, 0));
    m_rotation_only.setBasis(transform.inverse().getBasis());

    tf::Vector3 b_point;
    b_point.setX(-1);
    b_point.setY(0);
    b_point.setZ(0);
    m_delta_zero_twist_vector = m_rotation_only * b_point;  

    double x = 0.015481;
    double y = -0.219761;
    double z = -0.749076;
    
    std::pair<double, double> back_of_working_area;
    back_of_working_area.first = 0.021404;
    back_of_working_area.second = 0.390085;
    
    double back_x;
    double back_y;
    double back_z;

    double scale_factor = sqrt(pow(back_of_working_area.first - x, 2) + pow(back_of_working_area.second - y, 2) + 0.0004);

    back_x = x + m_delta_zero_twist_vector.getX() * scale_factor;               
    back_y = y + m_delta_zero_twist_vector.getY() * scale_factor;    
    back_z = z + m_delta_zero_twist_vector.getZ() * scale_factor;    

    Eigen::VectorXd lin_vel_x_only(3);
    lin_vel_x_only << 0.049631, 0, 0;

    Eigen::VectorXd ang_vel_zero(3);
    ang_vel_zero << 0, 0, 0;

    std::shared_ptr<GridSearch> m_grid_search;
    m_grid_search = std::make_shared<GridSearch>(m_pnh);
    double min_error_x, min_error_y, min_error_z, min_error;
    double t_spline;

    geometry_msgs::Point delta_pose;
    delta_pose.x = -0.171486;
    delta_pose.y = 0.354303;
    //delta_pose.y = 0.349303; <-- works
    delta_pose.z = -0.579945;
    
    CodianManager m_codian_manager;
    m_codian_manager.registerCodian(m_delta_frame_name);

    std::cout << "isin wa " << m_codian_manager.isInWorkingArea(delta_pose.x, delta_pose.y, delta_pose.z, 0.0) << '\n';

    m_grid_search->findMinError(x, y, z,
                back_x, back_y, back_z, 
                delta_pose,
                lin_vel_x_only, ang_vel_zero,
                min_error_x, min_error_y, min_error_z, min_error, 
                t_spline);
                
    return 0;
}