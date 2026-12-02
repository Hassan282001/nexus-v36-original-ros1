#ifndef JACOBIANS_GPS_2D_H_
#define JACOBIANS_GPS_2D_H_

#include <eigen3/Eigen/Dense>
#include "common.h"
namespace jac_2d{

void jacobian_x_full(double extrinsic_angle_, double left_base_to_gps_x, double
                     left_base_to_gps_y, double left_gps_position_x, double
                     left_gps_position_y, double right_gps_position_x, double
                     right_gps_position_y, double j[6]);

void jacobian_y_full(double extrinsic_angle_, double left_base_to_gps_x, double
                     left_base_to_gps_y, double left_gps_position_x, double
                     left_gps_position_y, double right_gps_position_x, double
                     right_gps_position_y, double j[6]);

void jacobian_yaw_full(double extrinsic_angle_, double left_gps_position_x,
  double left_gps_position_y, double right_gps_position_x, double
  right_gps_position_y, double j[6]);


}

#endif