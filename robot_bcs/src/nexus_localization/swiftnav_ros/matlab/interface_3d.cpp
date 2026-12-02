#include "interface_3d.h"

void getJacobians(Eigen::MatrixXd& pose_wrt_left, Eigen::MatrixXd& pose_wrt_mid, Eigen::MatrixXd& pose_wrt_right, 
                  const Eigen::Matrix4d& base_to_gps_frame_inverse, const Eigen::Vector3d& left, const Eigen::Vector3d& mid,
                  const Eigen::Vector3d& right)
{

    double a11, a12, a13, a14, a21, a22, a23, a24, a31, a32, a33, a34;
    a11 = base_to_gps_frame_inverse(0,0);
    a12 = base_to_gps_frame_inverse(0,1);
    a13 = base_to_gps_frame_inverse(0,2);
    a14 = base_to_gps_frame_inverse(0,3);
    
    a21 = base_to_gps_frame_inverse(1,0);
    a22 = base_to_gps_frame_inverse(1,1);
    a23 = base_to_gps_frame_inverse(1,2);
    a24 = base_to_gps_frame_inverse(1,3);
    
    a31 = base_to_gps_frame_inverse(2,0);
    a32 = base_to_gps_frame_inverse(2,1);
    a33 = base_to_gps_frame_inverse(2,2);
    a34 = base_to_gps_frame_inverse(2,3);

    double pose_l_x, pose_l_y, pose_l_z;
    pose_l_x = left(0);
    pose_l_y = left(1);
    pose_l_z = left(2);
    
    double pose_m_x, pose_m_y, pose_m_z;
    pose_m_x = mid(0);
    pose_m_y = mid(1);
    pose_m_z = mid(2);

    double pose_r_x, pose_r_y, pose_r_z;
    pose_r_x = right(0);
    pose_r_y = right(1);
    pose_r_z = right(2);

    jac_3d::jacobian2_full_wrt_left(a11, a12, a13, a14, a21, a22, a23, a24, a31, a32, a33, a34, 
    pose_l_x, pose_l_y, pose_m_x,
    pose_l_z, pose_m_y, pose_m_z, 
    pose_r_x, pose_r_y, pose_r_z, 
    pose_wrt_left);

    jac_3d::jacobian2_full_wrt_mid(a11, a12, a13, a14, a21, a22, a23, a24, a31, a32, a33, a34,  
    pose_l_x, pose_l_y, pose_m_x, 
    pose_l_z, pose_m_y, pose_m_z,  
    pose_r_x, pose_r_y, pose_r_z, 
    pose_wrt_mid);

    jac_3d::jacobian2_full_wrt_right(a11, a12, a13, a21, a22, a23, a24, a31, a32, a33, a34, 
    pose_l_x, pose_l_y, pose_m_x, 
    pose_l_z, pose_m_y, pose_m_z, 
    pose_r_x, pose_r_y, pose_r_z, 
    pose_wrt_right);

}
