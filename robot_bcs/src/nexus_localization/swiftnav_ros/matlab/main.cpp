#include "raw/jacobians.h"
#include "simplified/jacobians.h"
#include <iostream>
#include "random_utility.hpp"
using namespace nexus_utility;

void printArray(double* j, int N)
{
    for (int i = 0; i < N; i++)
    {
        std::cout << j[i] << ' ';
    }
    std::cout << '\n';
}

void ASSERT_ARRAY_EQ(double * j1, double * j2, int N)
{
    for (int i = 0; i < N; i++)
    {
        if (!((j1[i] - j2[i]) < 1e-6))
        {
            std::cout << "element " << i << " is not equal" << '\n';
            throw std::runtime_error("");
        }
    }

}


int main() 
{
    double a11, a12, a13, a14, a21, a22, a23, a24, a31, a32, a33, a34;
    a11 = 1; 
    a12 = 0; 
    a13 = 0; 
    a21 = 0; 
    a22 = 1; 
    a23 = 0; 
    a31 = 0; 
    a32 = 0; 
    a33 = 1; 
    a14 = 0;
    a24 = 0;
    a34 = 1;

    double p_lm_x, p_lm_y, p_lm_z;
    double p_rm_x, p_rm_y, p_rm_z;

    double j_x_raw[9];
    double j_y_raw[9];
    double j_z_raw[9];
    double j_roll_raw[9];
    double j_pitch_raw[9];
    double j_yaw_raw[9];

    double j_x_simplified[9];
    double j_y_simplified[9];
    double j_z_simplified[9];
    double j_roll_simplified[9];
    double j_pitch_simplified[9];
    double j_yaw_simplified[9];

    for (int i = 0; i < 20; i++)
    { 
        p_lm_x = fRand(-1, 1);
        p_lm_y = fRand(-1, 1);
        p_lm_z = fRand(-1, 1);

        p_rm_x = fRand(-1, 1);
        p_rm_y = fRand(-1, 1);
        p_rm_z = fRand(-1, 1);
        
        raw::jacobian_x_full(a14, a24, a34, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_x_raw);
        raw::jacobian_y_full(a14, a24, a34, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_y_raw);
        raw::jacobian_z_full(a14, a24, a34, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_z_raw);
        raw::jacobian_roll_full(a12, a13, a22, a23, a32, a33, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_roll_raw);

        std::chrono::time_point<std::chrono::high_resolution_clock> start = std::chrono::high_resolution_clock::now();
        raw::jacobian_pitch_full(a11, a12, a13, a21, a22, a23, a31, a32, a33, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_pitch_raw);
        std::chrono::time_point<std::chrono::high_resolution_clock> end = std::chrono::high_resolution_clock::now();
        double raw_elapsed = static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count());
        std::cout << raw_elapsed << '\n';

        raw::jacobian_yaw_full(a11, a21, a31, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_yaw_raw);

        Eigen::MatrixXd raw_jacobian = Eigen::MatrixXd::Zero(6,9);
        raw_jacobian(0,0) = j_x_raw[0];
        raw_jacobian(0,1) = j_x_raw[1];
        raw_jacobian(0,2) = j_x_raw[2];
        raw_jacobian(0,3) = j_x_raw[3];
        raw_jacobian(0,4) = j_x_raw[4];
        raw_jacobian(0,5) = j_x_raw[5];
        raw_jacobian(0,6) = j_x_raw[6];
        raw_jacobian(0,7) = j_x_raw[7];
        raw_jacobian(0,8) = j_x_raw[8];
        
        raw_jacobian(1,0) = j_y_raw[0];
        raw_jacobian(1,1) = j_y_raw[1];
        raw_jacobian(1,2) = j_y_raw[2];
        raw_jacobian(1,3) = j_y_raw[3];
        raw_jacobian(1,4) = j_y_raw[4];
        raw_jacobian(1,5) = j_y_raw[5];
        raw_jacobian(1,6) = j_y_raw[6];
        raw_jacobian(1,7) = j_y_raw[7];
        raw_jacobian(1,8) = j_y_raw[8];
        
        raw_jacobian(2,0) = j_z_raw[0];
        raw_jacobian(2,1) = j_z_raw[1];
        raw_jacobian(2,2) = j_z_raw[2];
        raw_jacobian(2,3) = j_z_raw[3];
        raw_jacobian(2,4) = j_z_raw[4];
        raw_jacobian(2,5) = j_z_raw[5];
        raw_jacobian(2,6) = j_z_raw[6];
        raw_jacobian(2,7) = j_z_raw[7];
        raw_jacobian(2,8) = j_z_raw[8];
        
        raw_jacobian(3,0) = j_roll_raw[0];
        raw_jacobian(3,1) = j_roll_raw[1];
        raw_jacobian(3,2) = j_roll_raw[2];
        raw_jacobian(3,3) = j_roll_raw[3];
        raw_jacobian(3,4) = j_roll_raw[4];
        raw_jacobian(3,5) = j_roll_raw[5];
        raw_jacobian(3,6) = j_roll_raw[6];
        raw_jacobian(3,7) = j_roll_raw[7];
        raw_jacobian(3,8) = j_roll_raw[8];
        
        raw_jacobian(4,0) = j_pitch_raw[0];
        raw_jacobian(4,1) = j_pitch_raw[1];
        raw_jacobian(4,2) = j_pitch_raw[2];
        raw_jacobian(4,3) = j_pitch_raw[3];
        raw_jacobian(4,4) = j_pitch_raw[4];
        raw_jacobian(4,5) = j_pitch_raw[5];
        raw_jacobian(4,6) = j_pitch_raw[6];
        raw_jacobian(4,7) = j_pitch_raw[7];
        raw_jacobian(4,8) = j_pitch_raw[8];
        
        raw_jacobian(5,0) = j_yaw_raw[0];
        raw_jacobian(5,1) = j_yaw_raw[1];
        raw_jacobian(5,2) = j_yaw_raw[2];
        raw_jacobian(5,3) = j_yaw_raw[3];
        raw_jacobian(5,4) = j_yaw_raw[4];
        raw_jacobian(5,5) = j_yaw_raw[5];
        raw_jacobian(5,6) = j_yaw_raw[6];
        raw_jacobian(5,7) = j_yaw_raw[7];
        raw_jacobian(5,8) = j_yaw_raw[8];
        
        Eigen::MatrixXd raw_covariance = Eigen::MatrixXd::Zero(6,6);
        raw_covariance = raw_jacobian * raw_jacobian.transpose();
        Eigen::LLT<Eigen::MatrixXd> lltOfA(raw_covariance); // compute the Cholesky decomposition of A
        if(lltOfA.info() == Eigen::NumericalIssue)
        {
            throw std::runtime_error("Possibly non semi-positive definitie matrix!");
        }    

        simplified::jacobian_x_full(a14, a24, a34, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_x_simplified);
        simplified::jacobian_y_full(a14, a24, a34, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_y_simplified);
        simplified::jacobian_z_full(a14, a24, a34, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_z_simplified);
        simplified::jacobian_roll_full(a12, a13, a22, a23, a32, a33, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_roll_simplified);

        std::chrono::time_point<std::chrono::high_resolution_clock> start_s = std::chrono::high_resolution_clock::now();
        simplified::jacobian_pitch_full(a11, a12, a13, a21, a22, a23, a31, a32, a33, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_pitch_simplified);
        std::chrono::time_point<std::chrono::high_resolution_clock> end_s = std::chrono::high_resolution_clock::now();
        double simplified_elapsed = static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(end_s - start_s).count());
        std::cout << simplified_elapsed << '\n';
        
        simplified::jacobian_yaw_full(a11, a21, a31, p_lm_x, p_lm_y, p_lm_z, p_rm_x, p_rm_y, p_rm_z, j_yaw_simplified);

        Eigen::MatrixXd simplified_jacobian = Eigen::MatrixXd::Zero(6,9);
        simplified_jacobian(0,0) = j_x_simplified[0];
        simplified_jacobian(0,1) = j_x_simplified[1];
        simplified_jacobian(0,2) = j_x_simplified[2];
        simplified_jacobian(0,3) = j_x_simplified[3];
        simplified_jacobian(0,4) = j_x_simplified[4];
        simplified_jacobian(0,5) = j_x_simplified[5];
        simplified_jacobian(0,6) = j_x_simplified[6];
        simplified_jacobian(0,7) = j_x_simplified[7];
        simplified_jacobian(0,8) = j_x_simplified[8];
        
        simplified_jacobian(1,0) = j_y_simplified[0];
        simplified_jacobian(1,1) = j_y_simplified[1];
        simplified_jacobian(1,2) = j_y_simplified[2];
        simplified_jacobian(1,3) = j_y_simplified[3];
        simplified_jacobian(1,4) = j_y_simplified[4];
        simplified_jacobian(1,5) = j_y_simplified[5];
        simplified_jacobian(1,6) = j_y_simplified[6];
        simplified_jacobian(1,7) = j_y_simplified[7];
        simplified_jacobian(1,8) = j_y_simplified[8];
        
        simplified_jacobian(2,0) = j_z_simplified[0];
        simplified_jacobian(2,1) = j_z_simplified[1];
        simplified_jacobian(2,2) = j_z_simplified[2];
        simplified_jacobian(2,3) = j_z_simplified[3];
        simplified_jacobian(2,4) = j_z_simplified[4];
        simplified_jacobian(2,5) = j_z_simplified[5];
        simplified_jacobian(2,6) = j_z_simplified[6];
        simplified_jacobian(2,7) = j_z_simplified[7];
        simplified_jacobian(2,8) = j_z_simplified[8];
        
        simplified_jacobian(3,0) = j_roll_simplified[0];
        simplified_jacobian(3,1) = j_roll_simplified[1];
        simplified_jacobian(3,2) = j_roll_simplified[2];
        simplified_jacobian(3,3) = j_roll_simplified[3];
        simplified_jacobian(3,4) = j_roll_simplified[4];
        simplified_jacobian(3,5) = j_roll_simplified[5];
        simplified_jacobian(3,6) = j_roll_simplified[6];
        simplified_jacobian(3,7) = j_roll_simplified[7];
        simplified_jacobian(3,8) = j_roll_simplified[8];
        
        simplified_jacobian(4,0) = j_pitch_simplified[0];
        simplified_jacobian(4,1) = j_pitch_simplified[1];
        simplified_jacobian(4,2) = j_pitch_simplified[2];
        simplified_jacobian(4,3) = j_pitch_simplified[3];
        simplified_jacobian(4,4) = j_pitch_simplified[4];
        simplified_jacobian(4,5) = j_pitch_simplified[5];
        simplified_jacobian(4,6) = j_pitch_simplified[6];
        simplified_jacobian(4,7) = j_pitch_simplified[7];
        simplified_jacobian(4,8) = j_pitch_simplified[8];
        
        simplified_jacobian(5,0) = j_yaw_simplified[0];
        simplified_jacobian(5,1) = j_yaw_simplified[1];
        simplified_jacobian(5,2) = j_yaw_simplified[2];
        simplified_jacobian(5,3) = j_yaw_simplified[3];
        simplified_jacobian(5,4) = j_yaw_simplified[4];
        simplified_jacobian(5,5) = j_yaw_simplified[5];
        simplified_jacobian(5,6) = j_yaw_simplified[6];
        simplified_jacobian(5,7) = j_yaw_simplified[7];
        simplified_jacobian(5,8) = j_yaw_simplified[8];
        
        Eigen::MatrixXd simplified_covariance = Eigen::MatrixXd::Zero(6,6);
        simplified_covariance = simplified_jacobian * simplified_jacobian.transpose();
        Eigen::LLT<Eigen::MatrixXd> lltOfB(simplified_covariance); // compute the Cholesky decomposition of A
        if(lltOfB.info() == Eigen::NumericalIssue)
        {
            throw std::runtime_error("lltOfB Possibly non semi-positive definitie matrix!");
        }    

        std::cout << "x" << '\n';
        ASSERT_ARRAY_EQ(j_x_simplified, j_x_raw, 9);

        std::cout << "y" << '\n';
        ASSERT_ARRAY_EQ(j_y_simplified, j_y_raw, 9);

        std::cout << "z" << '\n';
        ASSERT_ARRAY_EQ(j_z_simplified, j_z_raw, 9);

        std::cout << "roll" << '\n';
        ASSERT_ARRAY_EQ(j_roll_simplified, j_roll_raw, 9);

        std::cout << "pitch" << '\n';
        ASSERT_ARRAY_EQ(j_pitch_simplified, j_pitch_raw, 9);

        std::cout << "yaw" << '\n';
        ASSERT_ARRAY_EQ(j_yaw_simplified, j_yaw_raw, 9);
        
        std::cout << '\n';
    }

    return 0;
}