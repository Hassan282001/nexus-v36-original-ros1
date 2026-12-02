#ifndef GRID_SEARCH_H_
#define GRID_SEARCH_H_

#include "grid_sampler.h"
#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <string>
#include "codian_manager.h"
#include <future>
#include <omp.h>
#include "helper.h"
#include <chrono>
#include <boost/filesystem.hpp>
#include <regex>
#include "target_projection.hpp"

// Function to interpolate between two points
void interpolate(double point1_x, double point1_y, 
                 double point2_x, double point2_y, 
                 double t, double &result_x, double &result_y);

class GridSearch
{

    public:
    GridSearch(ros::NodeHandle& pnh);
    ros::NodeHandle m_pnh;
    std::string m_delta_frame_name;
    tf::TransformListener m_listener;
    std::map<double, std::shared_ptr<OuterGrid>> m_outer_grids;

    std::pair<double, double> get_error(double original_target_x, double original_target_y, double original_target_z, 
                                        double proposed_target_x, double proposed_target_y, double proposed_target_z,
                                        const geometry_msgs::Point& delta_pose,
                                        const Eigen::VectorXd& lin_vel, const Eigen::VectorXd& ang_vel
                                        );

    // Binary Search function to find the point with the smallest error
    void findMinError(double point1_x, double point1_y, double original_target_z,
                    double point2_x, double point2_y, double point2_z,
                    const geometry_msgs::Point& delta_pose,
                    const Eigen::VectorXd& lin_vel, const Eigen::VectorXd& ang_vel,
                    double &min_error_x, double &min_error_y, double &min_error_z, double& min_error, double& t_spline) ;

    double get_proposed_duration(double proposed_target_x, double proposed_target_y, double proposed_target_z, const geometry_msgs::Point& delta_pose);
};


                  
#endif