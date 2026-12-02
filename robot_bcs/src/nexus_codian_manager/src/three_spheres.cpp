#include "three_spheres.hpp"
namespace codian_td4_kinematics
{

    int trilaterate(const std::vector<double> &P1, const std::vector<double> &P2, const std::vector<double> &P3, const double &r1, const double &r2, const double &r3, std::vector<double> &p_12_a, std::vector<double> &p_12_b)
    {
        // temp1 = P2-P1
        std::vector<double> temp1 = {P2[0] - P1[0], P2[1] - P1[1], P2[2] - P1[2]};

        // e_x = temp1/norm(temp1)
        double norm_temp1 = norm(temp1);
        std::vector<double> e_x = {temp1[0] / norm_temp1, temp1[1] / norm_temp1, temp1[2] / norm_temp1};

        // temp2 = P3-P1
        std::vector<double> temp2 = {P3[0] - P1[0], P3[1] - P1[1], P3[2] - P1[2]};
        // i = dot(e_x,temp2)
        double i = dot_product(e_x, temp2);

        // temp3 = temp2 - i*e_x
        std::vector<double> temp3 = {temp2[0] - i * e_x[0], temp2[1] - i * e_x[1], temp2[2] - i * e_x[2]};
        // e_y = temp3/norm(temp3)
        double norm_temp3 = norm(temp3);
        std::vector<double> e_y = {temp3[0] / norm_temp3, temp3[1] / norm_temp3, temp3[2] / norm_temp3};
        // e_z = cross(e_x,e_y)
        std::vector<double> e_z;
        crossProduct(e_x, e_y, e_z);

        // d = norm(P2-P1)
        double d;
        // std::vector<double> p2_1 = {P2[0] - P1[0], P2[1] - P1[1], P2[2] - P1[2]};
        d = norm(temp1);

        // j = dot(e_y,temp2)
        double j = dot_product(e_y, temp2);

        // x = (r1*r1 - r2*r2 + d*d) / (2*d)
        double r1_square = r1 * r1;
        double r2_square = r2 * r2;

        double x = (r1_square - r2_square + d * d) / (2 * d);

        // y = (r1*r1 - r3*r3 -2*i*x + i*i + j*j) / (2*j)
        double y = (r1_square - r3 * r3 - 2 * i * x + i * i + j * j) / (2 * j);

        double temp4 = r1_square - x * x - y * y;

        if (temp4 < 0)
        {
            return 0;
        }

        double z = sqrt(temp4);

        double x_mul_e_x_0 = x * e_x[0];
        double y_mul_e_y_0 = y * e_y[0];
        double z_mul_e_z_0 = z * e_z[0];

        double P1_0_p_x_mul_e_x_0_p_y_mul_e_y_0 = P1[0] + x_mul_e_x_0 + y_mul_e_y_0;

        double x_mul_e_x_1 = x * e_x[1];
        double y_mul_e_y_1 = y * e_y[1];
        double z_mul_e_z_1 = z * e_z[1];

        double P1_1_p_x_mul_e_x_1_p_y_mul_e_y_1 = P1[1] + x_mul_e_x_1 + y_mul_e_y_1;

        double x_mul_e_x_2 = x * e_x[2];
        double y_mul_e_y_2 = y * e_y[2];
        double z_mul_e_z_2 = z * e_z[2];

        double P1_2_p_x_mul_e_x_2_p_y_mul_e_y_2 = P1[2] + x_mul_e_x_2 + y_mul_e_y_2;

        p_12_a = {P1_0_p_x_mul_e_x_0_p_y_mul_e_y_0 + z_mul_e_z_0, P1_1_p_x_mul_e_x_1_p_y_mul_e_y_1 + z_mul_e_z_1, P1_2_p_x_mul_e_x_2_p_y_mul_e_y_2 + z_mul_e_z_2};
        p_12_b = {P1_0_p_x_mul_e_x_0_p_y_mul_e_y_0 - z_mul_e_z_0, P1_1_p_x_mul_e_x_1_p_y_mul_e_y_1 - z_mul_e_z_1, P1_2_p_x_mul_e_x_2_p_y_mul_e_y_2 - z_mul_e_z_2};
        return 1;
    }

} // namespace codian_td4_kinematics
