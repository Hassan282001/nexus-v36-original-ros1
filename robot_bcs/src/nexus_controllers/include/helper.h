#ifndef HELPER_H_
#define HELPER_H_

#include <nexus_msgs/objectPoint.h>
#include <nexus_msgs/objectPoints.h>
#include "previous_point_checker.h"
#include <kinematics_constants.hpp>
#include <Eigen/Dense>
#include <iostream>
#include "modern_robotics/modern_robotics.h"
#include <algorithm>
#include <vector>

template <int DIM>
void findNeighbors(const nexus_msgs::objectPoints &measurements, double *query_pt, const std::vector<int> &input_indexes, const double &radius, std::vector<int> &output_indices);

template <int DIM>
int getNearest(const nexus_msgs::objectPoints &measurements, const std::vector<int> &input_indices, double *query_pt);

void getControlPoints(const double &x1, const double &y1, const double &z1, const double &x2, const double &y2, const double &z2, uint8_t profile_type, const double &parabolic_offset, std::vector<Vec3> &control_points);

#endif
