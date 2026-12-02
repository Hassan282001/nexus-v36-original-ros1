#include <ros/ros.h>
#include <gtest/gtest.h>
#include "interface_3d.h"
#include "interface_2d.h"
#include <eigen3/Eigen/Dense>
#include "random_utility.hpp"
using namespace nexus_utility;

Eigen::Matrix4d composeFromXYZRPYAW(double x, double y, double z, double roll, double pitch, double yaw)
{
    Eigen::Matrix4d T;
    double cy = cos(yaw);
    double cp = cos(pitch);
    double sp = sin(pitch);
    double sr = sin(roll);
    double sy = sin(yaw);
    double cr = cos(roll);

    T << cy*cp, cy*sp*sr-sy*cr, cy*sp*cr + sy*sr, x,
         sy*cp, sy*sp*sr+cy*cr, sy*sp*cr - cy*sr, y,
         -sp, cp*sr, cp*cr, z,
         0, 0, 0, 1;
    return T;
    
}

TEST(TESTSPSD, Test1)
{   

    for (int i = 0; i < 100; i++)
    {

        Eigen::MatrixXd pose_wrt_left;
        Eigen::MatrixXd pose_wrt_right;
        Eigen::MatrixXd pose_wrt_mid;

        Eigen::Matrix4d base_to_gps_frame_inverse = composeFromXYZRPYAW(fRand(-2.0, 2.0), fRand(-2.0, 2.0), fRand(-2.0, 2.0), fRand(-M_PI, M_PI), fRand(-M_PI, M_PI), fRand(-M_PI, M_PI));
        Eigen::Vector3d left; left << fRand(-2.0, 2.0), fRand(-2.0, 2.0), fRand(-2.0, 2.0);
        Eigen::Vector3d right; right << fRand(-2.0, 2.0), fRand(-2.0, 2.0), fRand(-2.0, 2.0);
        Eigen::Vector3d mid; mid << fRand(-2.0, 2.0), fRand(-2.0, 2.0), fRand(-2.0, 2.0);
        
        getJacobians(pose_wrt_left,  pose_wrt_mid, pose_wrt_right, 
                  base_to_gps_frame_inverse, left, mid,
                  right);

        Eigen::MatrixXd C = Eigen::MatrixXd::Zero(6,6);
        C = pose_wrt_left*pose_wrt_left.transpose() + pose_wrt_mid*pose_wrt_mid.transpose() + pose_wrt_right*pose_wrt_right.transpose();

        Eigen::LLT<Eigen::MatrixXd> lltOfC(C); // compute the Cholesky decomposition of C
        ASSERT_NE(lltOfC.info(), Eigen::NumericalIssue);

    }
    
}

TEST(TESTSPSD, Test2)
{   

    for (int i = 0; i < 100; i++)
    {
        
        double left_base_to_gps_x = fRand(-2.0, 2.0);
        double left_base_to_gps_y = fRand(-2.0, 2.0);
        double left_gps_position_x = fRand(-2.0, 2.0);
        double left_gps_position_y = fRand(-2.0, 2.0);
        double right_gps_position_x = fRand(-2.0, 2.0);
        double right_gps_position_y = fRand(-2.0, 2.0);
        double extrinsic_angle_ = fRand(-2.0, 2.0);

        Eigen::MatrixXd J_left;
        Eigen::MatrixXd J_right;
        
        getJacobians(left_base_to_gps_x, left_base_to_gps_y, 
                  left_gps_position_x, left_gps_position_y,
                  right_gps_position_x, right_gps_position_y,
                  extrinsic_angle_, J_left, J_right);

        Eigen::MatrixXd C = Eigen::MatrixXd::Zero(3,3);
        C = J_left*J_left.transpose() + J_right*J_right.transpose();
        Eigen::LLT<Eigen::MatrixXd> lltOfC(C); // compute the Cholesky decomposition of C
        ASSERT_NE(lltOfC.info(), Eigen::NumericalIssue);

    }
    
}
int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_spsd");
    return RUN_ALL_TESTS();    
}
