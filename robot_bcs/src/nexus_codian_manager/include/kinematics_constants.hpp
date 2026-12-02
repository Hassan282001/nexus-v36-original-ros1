#ifndef KINEMATICS_CONSTANTS_H
#define KINEMATICS_CONSTANTS_H
#include <math.h>
#include <stdlib.h>
#include <eigen3/Eigen/Dense>
#include <vector>
#include "vec_types/vec.h"

namespace codian_td4_kinematics
{
    const double L = 0.320;
    const double L_square = L * L;
    const double L_inv = (1 / L);

    const double l = 0.750;
    const double l_inv = 1 / l;
    const double l_square = l * l;

    const double SB_b = 0.450;
    const double SP_b = 0.150;

    const double min_limit = -35.5 * M_PI / 180.0;
    const double max_limit = +88 * M_PI / 180.0;

    const double angle_min = -35.5 * M_PI / 180.0; //-0.6195919
    const double angle_max = 88.0 * M_PI / 180.0;  // 1.53589

    const double bundle = 0.05;

    const double ball_limit = cos(1 * M_PI / 180.0);

    const double safe_dist_link = 0.04; // safe distance between links
    const double safe_dist_EE = 0.18;   // safe distance between links

    const double EE_size = 0.3; // largest dimension of the EE

    /* Workspace limits */
    // top and bottom
    const double Z_tw = 0.566;               // Top of working area from joints (refer to Codian manual p 37)
    const double padded_Z_tw = 0.566 + 0.0075; // Top of working area from joints (refer to Codian manual p 37)

    const double h_ws = 0.350; // Hight of workspace (refer to Codian manual p 33)

    const double zTop = -Z_tw;
    const double zBottom = zTop - h_ws;
    const double zConeTop = zTop - 0.2;

    // cylinder shapes
    const double c2_to_arc1 = 0.350;                                                                     // center to circle arc of j1
    const double rj2 = 0.400;                                                                            // radius of j2 circle
    const double c2_to_intsec = 0.180;                                                                   // center of j2 circle to intersection of two circles
    const double c2_to_c1 = (c2_to_arc1 * c2_to_arc1 - rj2 * rj2) / (2 * c2_to_intsec - 2 * c2_to_arc1); // center j2 circle to j1 circle
    const double rj1 = c2_to_c1 + c2_to_arc1;                                                            // radius of j1 circle

    // cone shape
    // const double angle_ws1 = 52*M_PI/180.0;
    const double tan_angle_ws1 = 0.1 / (0.4 - 0.2572);
    const double cz_cone1 = (-Z_tw - 0.25) - tan_angle_ws1 * 0.4;
    const double cx_cone1 = 0;

    const double tan_angle_ws2 = 0.15 / (0.35 - 0.15);
    const double cx_cone2 = -0.2;
    const double cz_cone2 = ((-Z_tw - 0.2) - tan_angle_ws2 * 0.35) + tan_angle_ws2 * cx_cone2;

    const Vec3 home_pose(0, 0, -0.584466);

    const std::vector<Vec3> shoulders = []
    {
        std::vector<Vec3> shoulders;
        shoulders.push_back({-SB_b / 2, 0.0, 0.0});
        shoulders.push_back({0, SB_b / 2, 0.0});
        shoulders.push_back({0, -SB_b / 2, 0.0});

        return shoulders;
    }();

    const double x_frame_shift = SB_b / 4 - SP_b / 4;

    const double SB_b_div_4 = SB_b / 4;
    const double SP_b_div_4 = SP_b / 4;

    const double SB_b_div_2 = SB_b / 2;
    const double SP_b_div_2 = SP_b / 2;

    const double alpha = (SB_b / 4) - (SP_b / 4);
    const double beta = (SB_b / 2) - (SP_b / 2);

    const double alpha_square = alpha * alpha;
    const double beta_square = beta * beta;

    const double alpha_square_p_L_square_m_l_square = alpha_square + L_square - l_square;
    const double beta_square_p_alpha_square_p_L_square_m_l_square = beta_square + alpha_square_p_L_square_m_l_square;
    const double R = SB_b / 2 - SP_b / 2;
    const Eigen::Vector3d Rv = {R, 0, 0};
    const Eigen::Matrix3d I = Eigen::Matrix3d::Identity(3, 3);

    const double psi1 = M_PI;
    const double psi2 = M_PI / 2;
    const double psi3 = -M_PI / 2;

    static constexpr double angle_threshold = 1.10403099; // atan(357.21142198984/180)
    static constexpr double cL_to_cR = 0.1102941176;      //(pow(350, 2) - pow(180, 2) - pow(357.21142198984, 2))/((2*180 - 2*350)*1000);
    static constexpr double Lr = cL_to_cR + 0.350;
    static constexpr double Sr = 0.4;

}

#endif
