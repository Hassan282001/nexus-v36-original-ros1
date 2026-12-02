#ifndef ODOMETRY_JACOBIAN_H_
#define ODOMETRY_JACOBIAN_H_

#include <eigen3/Eigen/Dense>

namespace odometry_jacobians
{

    // 3x3
    void jacobian_pose_wrt_pose(double bl, double bl_v, double br, double br_v,
                                double c1, double c2, double c3, double c4, double c5, double c6, double da_bl,
                                double da_fl, double da_br, double da_fr, double dt, double fl, double fl_v,
                                double fr, double fr_v, double ox, double oy, double radius_bl, double radius_fl, double radius_br, double radius_fr, double radius_multiplier,
                                double theta_, Eigen::Matrix3d &J);

    // 3x8
    void jacobian_pose_wrt_control(double bl, double bl_v, double br, double br_v,
                                   double c1, double c2, double c3, double c4, double c5, double c6, double c7,
                                   double c8, double c9, double da_bl, double da_fl, double da_br, double da_fr,
                                   double dt, double fl, double fl_v, double fr, double fr_v, double ox, double oy, double radius_bl, double radius_fl, double radius_br, double radius_fr,
                                   double radius_multiplier, double theta_, Eigen::MatrixXd &J);

    // 3x8
    void jacobian_velocity_wrt_control(double bl, double bl_v, double br, double br_v, double c1, double c2, double c3, double c4, double c5, double c6, double c7, double c8, double c9, double da_bl, double da_fl, double da_br, double da_fr, double fl, double fl_v, double fr, double fr_v, double ox, double oy,
                                       double radius_bl, double radius_fl, double radius_br, double radius_fr, double radius_multiplier, Eigen::MatrixXd &J);

}

#endif