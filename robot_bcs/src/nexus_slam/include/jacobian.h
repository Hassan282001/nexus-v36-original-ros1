#ifndef JACOBIAN_H_
#define JACOBIAN_H_

#include "mrpt_includes.h"
#include <math.h>

void compute_predicted_measurement_for_landmark(
    const double &x,
    const double &y,
    const double &z,
    const double &x_q,
    const double &y_q,
    const double &z_q,
    const double &r_q,
    const VectorXd &xf,
    VectorXd &zp // measurement
);

void measurement_jacobian_wrt_landmark(MatrixXd &Hf, const double &roll, const double &pitch, const double &yaw);
void measurement_jacobian_wrt_pose(MatrixXd &Hv, const VectorXd &xf, const double &x, const double &y, const double &z, const double &roll, const double &pitch, const double &yaw, bool twod);

void predict_jacobians(MatrixXd &Gv, MatrixXd &Gu,
                       const double &roll, const double &pitch, const double &yaw, const double &x_inc,
                       const double &y_inc, const double &z_inc, const double &roll_inc, const double &pitch_inc, const double &yaw_inc);

void inverse_jacobians(Eigen::MatrixXd &J_prev, Eigen::MatrixXd &J_current, const double &pitch, const double &pitch_next, const double &roll,
                       const double &roll_next, const double &x, const double &x_next, const double &y, const double &y_next, const double &yaw,
                       const double &yaw_next, const double &z, const double &z_next);

void inverse_rotate_point(
    const double &x, const double &y, const double &z, const double &r,
    double lx, double ly, double lz,
    double &gx, double &gy, double &gz);

void predict_jacobians_2D(MatrixXd &Gu, MatrixXd &Gv, double yaw, double yaw_inc, double x_inc, double y_inc);

void inverse_jacobians_2D(Eigen::MatrixXd &J_prev, Eigen::MatrixXd &J_current, double yaw, double yaw_next, double x, double x_next, double y, double y_next);

#endif