#ifndef GPS_JACOBIAN_INTERFACE_H_
#define GPS_JACOBIAN_INTERFACE_H_

#include "jacobian_3d/jacobians.h"

void getJacobians(Eigen::MatrixXd& pose_wrt_left, Eigen::MatrixXd& pose_wrt_mid, Eigen::MatrixXd& pose_wrt_right, 
                  const Eigen::Matrix4d& base_to_gps_frame_inverse, const Eigen::Vector3d& left, const Eigen::Vector3d& mid,
                  const Eigen::Vector3d& right);

#endif