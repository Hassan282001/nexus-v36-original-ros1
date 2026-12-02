#ifndef GPS_JACOBIAN_INTERFACE_2D_H_
#define GPS_JACOBIAN_INTERFACE_2D_H_
#include "jacobian_2d/jacobians.h"

void getJacobians(const double& left_base_to_gps_x, const double& left_base_to_gps_y, 
                  const double& left_gps_position_x, const double& left_gps_position_y,
                  const double& right_gps_position_x, const double& right_gps_position_y,
                  const double& extrinsic_angle_, Eigen::MatrixXd& J_left, Eigen::MatrixXd& J_right);

#endif