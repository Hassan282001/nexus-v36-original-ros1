#include "interface_2d.h"


void getJacobians(const double& left_base_to_gps_x, const double& left_base_to_gps_y, 
                  const double& left_gps_position_x, const double& left_gps_position_y,
                  const double& right_gps_position_x, const double& right_gps_position_y,
                  const double& extrinsic_angle_, Eigen::MatrixXd& J_left, Eigen::MatrixXd& J_right)

{
    double j_x[6];
    double j_y[6];
    double j_yaw[6];
    
    jac_2d::jacobian_x_full(extrinsic_angle_, left_base_to_gps_x,
                    left_base_to_gps_y, left_gps_position_x,
                    left_gps_position_y, right_gps_position_x,
                    right_gps_position_y, j_x);

    jac_2d::jacobian_y_full(extrinsic_angle_, left_base_to_gps_x,
                    left_base_to_gps_y, left_gps_position_x,
                    left_gps_position_y, right_gps_position_x,
                    right_gps_position_y, j_y);

    jac_2d::jacobian_yaw_full(extrinsic_angle_, left_gps_position_x,
                     left_gps_position_y, right_gps_position_x,
                     right_gps_position_y, j_yaw);

    J_left = Eigen::MatrixXd::Zero(3, 3);
    J_right = Eigen::MatrixXd::Zero(3, 3);
    
    J_left(0, 0) = j_x[0];
    J_left(0, 1) = j_x[1];
    J_left(0, 2) = j_x[2];

    J_right(0, 0) = j_x[3];
    J_right(0, 1) = j_x[4];
    J_right(0, 2) = j_x[5];
    
    J_left(1, 0) = j_y[0];
    J_left(1, 1) = j_y[1];
    J_left(1, 2) = j_y[2];
    
    J_right(1, 0) = j_y[3];
    J_right(1, 1) = j_y[4];
    J_right(1, 2) = j_y[5];
    
    J_left(2, 0) = j_yaw[0];
    J_left(2, 1) = j_yaw[1];
    J_left(2, 2) = j_yaw[2];
    
    J_right(2, 0) = j_yaw[3];
    J_right(2, 1) = j_yaw[4];
    J_right(2, 2) = j_yaw[5];
    
}
