#ifndef JACOBIANS_GPS_3D_H_
#define JACOBIANS_GPS_3D_H_
#include "common.h"
#include <eigen3/Eigen/Dense>

namespace jac_3d
{
  
void jacobian2_full_wrt_left(double a11, double a12, double a13, double a14,
  double a21, double a22, double a23, double a24, double a31, double a32, double
  a33, double a34, double pose_l_x, double pose_l_y, double pose_m_x, double
  pose_l_z, double pose_m_y, double pose_m_z, double pose_r_x, double pose_r_y,
  double pose_r_z, Eigen::MatrixXd& J);

void jacobian2_full_wrt_right(double a11, double a12, double a13, double a21,
  double a22, double a23, double a24, double a31, double a32, double a33, double
  a34, double pose_l_x, double pose_l_y, double pose_m_x, double pose_l_z,
  double pose_m_y, double pose_m_z, double pose_r_x, double pose_r_y, double
  pose_r_z, Eigen::MatrixXd& J);

void jacobian2_full_wrt_mid(double a11, double a12, double a13, double a14,
  double a21, double a22, double a23, double a24, double a31, double a32, double
  a33, double a34, double pose_l_x, double pose_l_y, double pose_m_x, double
  pose_l_z, double pose_m_y, double pose_m_z, double pose_r_x, double pose_r_y,
  double pose_r_z, Eigen::MatrixXd& J);

}
#endif