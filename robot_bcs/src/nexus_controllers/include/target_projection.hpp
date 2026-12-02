#ifndef TARGET_PROJECTION_HPP_
#define TARGET_PROJECTION_HPP_

#include <eigen3/Eigen/Dense>
#include <geometry_msgs/PointStamped.h>
#include "modern_robotics/modern_robotics.h"
#include <tf/transform_listener.h>

Eigen::VectorXd transformPointBodyFrame(const Eigen::MatrixXd &transform, const Eigen::VectorXd &point);
Eigen::VectorXd getPredictedLocation(const Eigen::VectorXd &landmark_location, const Eigen::VectorXd &lin_vel, const Eigen::VectorXd &ang_vel, const double &dt);
void transformStaticPoint(const double &x, const double &y, const double &z, const std::string &from, const std::string &to, geometry_msgs::PointStamped &point_out, const tf::TransformListener&);
void transformAndProject(double &x_delta, double &y_delta, double &z_delta, 
                         const Eigen::VectorXd &lin_vel, const Eigen::VectorXd &ang_vel, 
                         std::string from, std::string to,
                         const double &dt, const tf::TransformListener& listener);
Eigen::VectorXd getPredictedLocation(const Eigen::VectorXd &landmark_location, const Eigen::VectorXd &lin_vel, const Eigen::VectorXd &ang_vel, const double &dt);

#endif