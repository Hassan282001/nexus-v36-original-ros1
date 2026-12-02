#include "kinematics.hpp"
#include <ros/console.h>
namespace codian_td4_kinematics
{
    bool in_joint_limits(const double &angle)
    {
        return ((angle > angle_min) && (angle < angle_max));
    }

    TD4_Codian::TD4_Codian(const std::vector<std::pair<double, double>> &wall_points, const std::vector<std::pair<double, double>> &wall_points_shrunk, const bool debug)
    {
        debug_ = debug;
        wall_points_ = wall_points;
        wall_points_shrunk_ = wall_points_shrunk;

        phi1.row(0) << cos(psi1), sin(psi1), 0;
        phi1.row(1) << -sin(psi1), cos(psi1), 0;
        phi1.row(2) << 0, 0, 1;

        phi2.row(0) << cos(psi2), sin(psi2), 0;
        phi2.row(1) << -sin(psi2), cos(psi2), 0;
        phi2.row(2) << 0, 0, 1;

        phi3.row(0) << cos(psi3), sin(psi3), 0;
        phi3.row(1) << -sin(psi3), cos(psi3), 0;
        phi3.row(2) << 0, 0, 1;
    }

    TD4_Codian::~TD4_Codian()
    {
    }

    int TD4_Codian::process_ik_pairs(const double &x, const double &y, const double &z, const double &a1min, const double &a1max, const double &a2min, const double &a2max, const double &a3min, const double &a3max, double &j1, double &j2, double &j3, bool check_ws_limit) const
    {

        std::vector<double> j1_vec;
        std::vector<double> j2_vec;
        std::vector<double> j3_vec;

        if (in_joint_limits(a1min))
            j1_vec.push_back(a1min);

        if (in_joint_limits(a1max))
            j1_vec.push_back(a1max);

        if (in_joint_limits(a2min))
            j2_vec.push_back(a2min);

        if (in_joint_limits(a2max))
            j2_vec.push_back(a2max);

        if (in_joint_limits(a3min))
            j3_vec.push_back(a3min);

        if (in_joint_limits(a3max))
            j3_vec.push_back(a3max);

        if ((j1_vec.size() > 1) || (j2_vec.size() > 1) || (j3_vec.size() > 1))
        {
            std::cerr << "joint size > 1 in inverse kinematics" << '\n';
            return 0;
        }

        if (j1_vec.empty() || j2_vec.empty() || j3_vec.empty())
        {
            return 0;
        }

        j1 = j1_vec[0];
        j2 = j2_vec[0];
        j3 = j3_vec[0];
        return 1;
    }

    bool TD4_Codian::workspace_limit(const double &x, const double &y, const double &z, const double shrink_distance) const
    {

        /* Top and bottom limit of workspace */

        if (z < (zBottom + shrink_distance))
        {
            if (debug_)
                std::cerr << "z<zBottom: "
                          << " z " << z << " zBottom " << zBottom << '\n';

            return false;
        }
        if (z > (zTop - shrink_distance))
        {
            if (debug_)
                std::cerr << "z>zTop: "
                          << " z " << z << " zTop " << zTop << '\n';
            return false;
        }

        /* Cylindrical shapes */
        // J1 circle
        double y_square = y * y;

        double x_frame_shift_m_x = x_frame_shift - x;

        double dist_cyl1 = ((x_frame_shift_m_x - c2_to_c1) * (x_frame_shift_m_x - c2_to_c1)) + (y_square);

        if (dist_cyl1 > ((rj1 * rj1) - shrink_distance))
        {
            if (debug_)
                std::cerr << "dist_cyl1>rj1*rj1 "
                          << " dist_cyl1: " << dist_cyl1 << ' ' << "rj1*rj1 " << rj1 * rj1 << '\n';
            return false;
        }

        // J2 circle
        double dist_cyl2 = (x_frame_shift_m_x * x_frame_shift_m_x) + (y_square);

        if (dist_cyl2 > ((rj2 * rj2) - shrink_distance))
        {
            if (debug_)
                std::cerr << "dist_cyl2>rj2*rj2 "
                          << "dist_cyl2: " << dist_cyl2 << " rj2*rj2: " << rj2 * rj2 << '\n';
            return false;
        }

        if (z < (-Z_tw - 0.2))
        {
            /* Conical shapes */
            double dist_con1 = (tan_angle_ws1)*sqrt(((cx_cone1 + x_frame_shift_m_x) * (cx_cone1 + x_frame_shift_m_x)) + (y_square)) - (z - cz_cone1);
            if (dist_con1 > (0 - shrink_distance))
            {
                if (debug_)
                    std::cerr << "dist_con1>0 " << dist_con1 << '\n';
                return false;
            }

            double dist_con2 = (tan_angle_ws2)*sqrt(((cx_cone2 + x_frame_shift_m_x) * (cx_cone2 + x_frame_shift_m_x)) + (y_square)) - (z - cz_cone2);
            if (dist_con2 > (0 - shrink_distance))
            {
                if (debug_)
                    std::cerr << "dist_con2>0 " << dist_con2 << '\n';
                return false;
            }
        }

        return true;
    }

    bool TD4_Codian::workspace_limit_interface(const double &x, const double &y, const double &z, const double shrink_distance) const
    {
        return workspace_limit(x + x_frame_shift, y, z, shrink_distance) && check_wall_limit(x, y, shrink_distance);
    }

    bool TD4_Codian::check_wall_limit(const double &x, const double &y, const double shrink_distance) const
    {
        if (wall_points_.size() == 0)
        {
            return true;
        }

        if (shrink_distance > 1e-4)
        {
            if (doIntersect(std::make_pair(0, 0), std::make_pair(x, y), wall_points_shrunk_[0], wall_points_shrunk_[1]))
            {
                if (debug_)
                    std::cerr << "shrunk wall limit breached" << '\n';
                return false;
            }
        }

        if (doIntersect(std::make_pair(0, 0), std::make_pair(x, y), wall_points_[0], wall_points_[1]))
        {
            if (debug_)
                std::cerr << "non shrunk wall limit breached" << '\n';
            return false;
        }

        return true;
    }

    TD4_Codian::INVERSE_KINEMATIC_RESULT TD4_Codian::inverse_kinematics(const Vec3 &pose, Vec3 &joints, bool check_ws_limit) const
    {

        /* offset cartesian coordiantes wrt robot base frame */
        double x = pose[0] + x_frame_shift;
        double y = pose[1];
        double z = pose[2];

        /* Check workspace limits as shown in manual p 33 */
        if ((!workspace_limit(x, y, z)) && check_ws_limit)
        {
            ROS_DEBUG("workspace limit!");
            return TD4_Codian::INVERSE_KINEMATIC_RESULT::WORKSPACE_VIOLATION;
        }

        double two_mul_z_mul_L = 2 * z * L;
        double x_square = x * x;
        double y_square = y * y;
        double z_square = z * z;
        double two_mul_x_mul_alpha = 2 * x * alpha;
        double two_mul_y_mul_beta = 2 * y * beta;
        double x_square_p_y_square_p_z_square = x_square + y_square + z_square;
        double two_mul_y_mul_L = 2 * y * L;
        double two_mul_beta_mul_L = 2 * beta * L;

        double E1 = 2 * x * L + 2 * alpha * L;
        double F1 = two_mul_z_mul_L;
        double G1 = x_square_p_y_square_p_z_square + two_mul_x_mul_alpha + alpha_square_p_L_square_m_l_square;

        double E2 = -two_mul_y_mul_L + two_mul_beta_mul_L;
        double F2 = two_mul_z_mul_L;
        double G2 = x_square_p_y_square_p_z_square - two_mul_x_mul_alpha - two_mul_y_mul_beta + beta_square_p_alpha_square_p_L_square_m_l_square;

        double E3 = two_mul_y_mul_L + two_mul_beta_mul_L;
        double F3 = two_mul_z_mul_L;
        double G3 = x_square_p_y_square_p_z_square - two_mul_x_mul_alpha + two_mul_y_mul_beta + beta_square_p_alpha_square_p_L_square_m_l_square;

        double rabicand1 = E1 * E1 + F1 * F1 - G1 * G1;
        double rabicand2 = E2 * E2 + F2 * F2 - G2 * G2;
        double rabicand3 = E3 * E3 + F3 * F3 - G3 * G3;

        if ((rabicand1 < 0) || (rabicand2 < 0) || (rabicand3 < 0))
        {
            joints[0] = std::nan("");
            joints[1] = std::nan("");
            joints[2] = std::nan("");
            return TD4_Codian::INVERSE_KINEMATIC_RESULT::KINEMATIC_ERROR;
        }

        double sqrt_rabicand1 = sqrt(rabicand1);
        double sqrt_rabicand2 = sqrt(rabicand2);
        double sqrt_rabicand3 = sqrt(rabicand3);

        double G1_m_E1 = G1 - E1;
        double tmin1 = (-F1 - sqrt_rabicand1) / (G1_m_E1);
        double tmax1 = (-F1 + sqrt_rabicand1) / (G1_m_E1);

        double G2_m_E2 = G2 - E2;
        double tmin2 = (-F2 - sqrt_rabicand2) / (G2_m_E2);
        double tmax2 = (-F2 + sqrt_rabicand2) / (G2_m_E2);

        double G3_m_E3 = G3 - E3;
        double tmin3 = (-F3 - sqrt_rabicand3) / (G3_m_E3);
        double tmax3 = (-F3 + sqrt_rabicand3) / (G3_m_E3);

        double a1min = 2 * atan(tmin1);
        double a1max = 2 * atan(tmax1);

        double a2min = 2 * atan(tmin2);
        double a2max = 2 * atan(tmax2);

        double a3min = 2 * atan(tmin3);
        double a3max = 2 * atan(tmax3);

        double j1, j2, j3;
        int ret = process_ik_pairs(x, y, z, a1min, a1max, a2min, a2max, a3min, a3max, j1, j2, j3, check_ws_limit);

        if (j1 == a1max)
            ROS_FATAL("We have Selected the Maximal Coordinate!");

        if (ret) 
        {
            joints[0] = j1;
            joints[1] = j2;
            joints[2] = j3;
            return TD4_Codian::INVERSE_KINEMATIC_RESULT::SUCCESS;
        }
        else
        {
            joints[0] = std::nan("");
            joints[1] = std::nan("");
            joints[2] = std::nan("");
            return TD4_Codian::INVERSE_KINEMATIC_RESULT::KINEMATIC_ERROR;
        }

    }

    int TD4_Codian::forward_kinematics(const Vec3 &joints, Vec3 &pose) const
    {
        assert(joints.size() == 3);

        double x1, y1, z1, x2, y2, z2, x3, y3, z3;
        elbowPoints(joints[0], joints[1], joints[2], x1, y1, z1, x2, y2, z2, x3, y3, z3);

        // Shift on EE
        x1 = x1 + (SP_b_div_4);
        x2 = x2 - (SP_b_div_4);
        x3 = x3 - (SP_b_div_4);

        y2 = y2 - (SP_b_div_2);
        y3 = y3 + (SP_b_div_2);

        // https://stackoverflow.com/questions/1406375/finding-intersection-points-between-3-spheres
        std::vector<double> P1 = {x1, y1, z1};
        std::vector<double> P2 = {x2, y2, z2};
        std::vector<double> P3 = {x3, y3, z3};
        std::vector<double> p_12_a;
        std::vector<double> p_12_b;

        double x, y, z;
        if (trilaterate(P1, P2, P3, l, l, l, p_12_a, p_12_b))
        {

            bool cond_l = p_12_a[2] < p_12_b[2];

            z = cond_l ? p_12_a[2] : p_12_b[2];
            x = cond_l ? p_12_a[0] : p_12_b[0];
            y = cond_l ? p_12_a[1] : p_12_b[1];
            pose[0] = x - x_frame_shift;
            pose[1] = y;
            pose[2] = z;
            return 1;
        }
        else
        {
            z = std::nan("");
            x = std::nan("");
            y = std::nan("");
            pose[0] = x;
            pose[1] = y;
            pose[2] = z;
            return 0;
        }
    }

    void TD4_Codian::elbowPoints(const double &j1, const double &j2, const double &j3,
                                 double &x1, double &y1, double &z1,
                                 double &x2, double &y2, double &z2,
                                 double &x3, double &y3, double &z3) const
    {

        /* elbow points, wrt local frame */
        x1 = (-SB_b_div_4) - (L * cos(j1));
        y1 = 0;
        z1 = -L * sin(j1);

        x2 = (SB_b_div_4);
        y2 = (SB_b_div_2) + L * cos(j2);
        z2 = -L * sin(j2);

        x3 = (SB_b_div_4);
        y3 = (-SB_b_div_2) - L * cos(j3);
        z3 = -L * sin(j3);
    }

    void TD4_Codian::get_elbow_points(const Vec3 &joints, std::vector<Vec3> &out) const
    {
        assert(joints.size() == 3);

        out.clear();
        double x1, x2, x3, y1, y2, y3, z1, z2, z3;
        std::vector<Vec3> elbow;
        elbowPoints(joints[0], joints[1], joints[2],
                    x1, y1, z1,
                    x2, y2, z2,
                    x3, y3, z3);
        out.push_back(Vec3(x1 - SB_b_div_4, y1, z1));
        out.push_back(Vec3(x2 - SB_b_div_4, y2, z2));
        out.push_back(Vec3(x3 - SB_b_div_4, y3, z3));
    }

    void TD4_Codian::get_wrist_points(const Vec3 &pose, std::vector<Vec3> &out) const
    {
        assert(pose.size() == 3);
        out.clear();
        out.push_back({pose[0] - SP_b_div_2, pose[1], pose[2]});
        out.push_back({pose[0], pose[1] + SP_b_div_2, pose[2]});
        out.push_back({pose[0], pose[1] - SP_b_div_2, pose[2]});
    }

    void TD4_Codian::jacobianInverse(const Vec3 &pose, Eigen::Matrix3d &iJ)
    {
        double t2;
        double t4;
        double t5;
        double t6;
        double t8;
        double t11;
        double t13;
        double t14;
        double t3;
        double t10;
        double t7;
        double t17;
        double t18;
        double t21;
        double t9;
        double t23;
        double t24;
        double t28;
        double t29;
        double t30;
        double t31;
        double t34;
        double t35;
        double t32;
        double t33;
        double t42;
        double t43;
        double t47;
        double t48;
        double t49;
        double t50;
        double t51;
        double t52;
        double t53;
        double t54;
        double px;
        double py;
        double pz;
        px = pose[0];
        py = pose[1];
        pz = pose[2];

        //     This function was generated by the Symbolic Math Toolbox version 8.1.
        //     14-Apr-2022 18:16:46
        t2 = px + x_frame_shift;
        t4 = px * 2.0;
        t5 = x_frame_shift * 2.0;
        t6 = t4 + t5;
        t8 = pz * pz;
        t11 = t2 * t2;
        t13 = alpha * t6;
        t14 = py * py;
        t3 = (((alpha_square_p_L_square_m_l_square + t8) + t11) + t13) + t14;
        t10 = L * alpha * 2.0;
        t2 = L * t6;
        t7 = t10 + t2;
        t17 = L * L;
        t18 = t8 * t17 * 4.0;
        t6 = (-(t3 * t3) + t7 * t7) + t18;
        t21 = L * pz * 2.0;
        t9 = t21 + std::sqrt(t6);
        t2 = (((((alpha_square_p_L_square_m_l_square + t8) - t10) + t11) - t2) + t13) +
             t14;
        t23 = alpha * 2.0;
        t24 = 1.0 / (t2 * t2);
        t28 = 1.0 / (t24 * (t9 * t9) + 1.0);
        t29 = 1.0 / std::sqrt(t6);
        t30 = 1.0 / t2;
        t10 = beta * py * 2.0;
        t31 = ((((beta_square_p_alpha_square_p_L_square_m_l_square + t8) + t11) - t13) + t14) - t10;
        t34 = L * beta * 2.0;
        t35 = L * py * 2.0;
        t32 = t34 - t35;
        t2 = (t18 - t31 * t31) + t32 * t32;
        t33 = t21 + std::sqrt(t2);
        t6 = ((((((beta_square_p_alpha_square_p_L_square_m_l_square + t8) + t11) - t13) + t14) - t34) +
              t35) -
             t10;
        t42 = 1.0 / (t6 * t6);
        t43 = (t4 + t5) - t23;
        t47 = 1.0 / (t42 * (t33 * t33) + 1.0);
        t48 = 1.0 / std::sqrt(t2);
        t49 = 1.0 / t6;
        t50 = L * 2.0;
        t51 = beta * 2.0;
        t52 = py * 2.0;
        t53 = ((((beta_square_p_alpha_square_p_L_square_m_l_square + t8) + t11) - t13) + t14) + t10;
        t54 = t34 + t35;
        t6 = (t18 - t53 * t53) + t54 * t54;
        t18 = t21 + std::sqrt(t6);
        t2 = ((((((beta_square_p_alpha_square_p_L_square_m_l_square + t8) + t11) - t13) + t14) - t34) -
              t35) +
             t10;
        t34 = 1.0 / (t2 * t2);
        t35 = 1.0 / (t34 * (t18 * t18) + 1.0);
        t10 = 1.0 / std::sqrt(t6);
        t2 = 1.0 / t2;
        t6 = pz * t17 * 8.0;
        iJ(0, 0) = t28 * (t29 * t30 * (L * t7 * 4.0 - t3 * ((t4 + t5) + t23) * 2.0) * 0.5 - t9 * t24 * (((L * -2.0 + t4) + t5) + t23)) * -2.0;
        iJ(1, 0) = t47 * (t33 * t42 * t43 + t31 * t43 * t48 * t49) * 2.0;
        iJ(2, 0) = t35 * (t43 * t18 * t34 + t43 * t53 * t10 * t2) * 2.0;
        iJ(0, 1) = t28 * (py * t9 * t24 * 2.0 + py * t3 * t29 * t30 * 2.0) * 2.0;
        iJ(1, 1) = t47 * (t48 * t49 * (L * t32 * 4.0 - t31 * (t51 - t52) * 2.0) * 0.5 + t33 * t42 * ((t50 - t51) + t52)) * 2.0;
        iJ(2, 1) = t35 * (t18 * t34 * ((-t50 + t51) + t52) + t10 * t2 * (t53 * (t51 + t52) * 2.0 - L * t54 * 4.0) * 0.5) * 2.0;
        iJ(0, 2) = t28 * (t30 * (t50 - t29 * (pz * t3 * 4.0 - pz * t17 * 8.0) * 0.5) - pz * t9 * t24 * 2.0) * -2.0;
        iJ(1, 2) = t47 * (t49 * (t50 + t48 * (t6 - pz * t31 * 4.0) * 0.5) - pz * t33 * t42 * 2.0) * -2.0;
        iJ(2, 2) = t35 * (t2 * (t50 + t10 * (t6 - pz * t53 * 4.0) * 0.5) - pz * t18 * t34 * 2.0) * -2.0;
    }

    bool TD4_Codian::velocityInverseKinematics(const Vec3 &pose, const Vec3 &joints, const Vec3 &pose_d, Vec3 &joints_d)
    {

        Eigen::Vector3d pd, qd;
        pd << pose_d[0], pose_d[1], pose_d[2];

        Eigen::Matrix3d iJ; // joints wrt pose
        jacobianInverse(pose, iJ);

        qd = iJ * pd;

        joints_d[0] = qd(0);
        joints_d[1] = qd(1);
        joints_d[2] = qd(2);

        return true;
    }

    bool TD4_Codian::velocityForwardKinematics(const Vec3 &pose, const Vec3 &joints, Vec3 &pose_d, const Vec3 &joints_d)
    {

        Eigen::Vector3d qd, pd;
        qd << joints_d[0], joints_d[1], joints_d[2];

        Eigen::Matrix3d iJ;
        jacobianInverse(pose, iJ); // joints wrt pose

        pd = iJ.inverse() * qd;

        pose_d[0] = pd(0);
        pose_d[1] = pd(1);
        pose_d[2] = pd(2);

        return true;
    }

    double normalize_angle(double phi)
    {

        // Normalize phi to be between -pi and pi
        while (phi > M_PI)
        {
            phi = phi - 2 * M_PI;
        }

        while (phi < -M_PI)
        {
            phi = phi + 2 * M_PI;
        }

        return phi;
    }

    double getRadius(const double &theta1)
    {
        double angle = normalize_angle(theta1);

        double radius;
        if (fabs(angle) < angle_threshold)
        {
            double theta2 = angle - asin(cL_to_cR * sin(M_PI - angle) / Lr);
            radius = (Lr * cos(theta2) - cL_to_cR) / cos(angle);
        }
        else
        {
            radius = 0.400;
        }

        return radius;
    }

    double getAngle(const tf::Vector3 &v)
    {
        return atan2(v.getY(), v.getX());
    }

}
