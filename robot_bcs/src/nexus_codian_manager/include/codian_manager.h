#ifndef CODIAN_MANAGER_H_
#define CODIAN_MANAGER_H_

#include <ros/ros.h>
#include "kinematics.hpp"
#include "kinematics_constants.hpp"
#include <unordered_map>
#include <string>
#include <memory>
#include <tf/transform_listener.h>
#include <cstdio>
#include <random>
#include <chrono>
#include "utility.h"

using namespace codian_td4_kinematics;

typedef std::unordered_map<std::string, std::shared_ptr<TD4_Codian>> codian_map_type;
typedef std::unordered_map<std::string, double> codian_base_coordinate_map_type;
typedef std::unordered_map<std::string, std::vector<std::pair<double, double>>> codian_delta_coordinate_map_type;

class CodianManager
{
public:
    CodianManager(const bool debug = false) { m_debug = debug; }

    void registerCodian(const std::string &frame_name);
    bool getWallPoints(const double &wall_y_coordinate, std::vector<std::pair<double, double>> &wall_delta_points) const;
    bool getRotationMatrix(const std::string &from, const std::string &to, tf::StampedTransform &rotation_only) const;
    bool getFullMatrix(const std::string &from, const std::string &to, tf::StampedTransform &transform) const;

    const std::vector<std::pair<double, double>> &getDeltaWallCoordinate() const;
    bool isInFront(double x, double y, double z) const;
    bool isBehind(double x_base, double y_base, double z_base) const;

    bool isInFrontExclusive(double x, double y, double z, double, double) const;
    bool isBehindExclusive(double x_base, double y_base, double z_base, double, double) const;

    const std::vector<std::pair<double, double>> &getDeltaWallShrunkCoordinate() const;

    bool isInWorkingArea(double x, double y, double z, const double shrink_distance = 0.0) const;
    bool transformWallPointsToDeltaFrame(const std::vector<std::pair<double, double>> &wall_points, std::vector<std::pair<double, double>> &wall_delta_points) const;
    bool sampleRandom2DPoint(geometry_msgs::Point &random_point, const double &z) const;
    
    bool sampleRandom2DPointinRange(geometry_msgs::Point &random_point, const double &z,
                                                double& min_angle,  double& max_angle,
                                                double& min_radius,  double& max_radius) const;

    const std::string getDeltaFrameName() const { return m_delta_frame_name; }

    const tf::Vector3 &getLeftSideVector() { return m_left_side_vector; }
    const tf::Vector3 &getRightSideVector() { return m_right_side_vector; }
    void getSideVector(const tf::Vector3 &b, tf::Vector3 &side_vector);
    
    bool getIntersectionOfBackOfWA(const double& y_coordinate_base, std::pair<double, double>& out_pair);

private:
    ros::NodeHandle m_nh;
    double m_base_wall_coordinate = std::nan("");
    std::vector<std::pair<double, double>> m_delta_wall_coordinate;
    std::vector<std::pair<double, double>> m_delta_wall_shrunk_coordinate;

    std::string m_delta_frame_name;
    tf::TransformListener m_listener;
    std::shared_ptr<TD4_Codian> m_codian;
    tf::StampedTransform m_rotation_only;
    tf::StampedTransform m_full_transform;
    tf::Transform m_full_transform_inverse;
    tf::Vector3 m_left_side_vector;
    tf::Vector3 m_right_side_vector;

    double m_x_center_base_c1;
    double m_y_center_base_c1;
    double m_x_center_base_c2;
    double m_y_center_base_c2;
    

    bool m_debug;
};

#endif
