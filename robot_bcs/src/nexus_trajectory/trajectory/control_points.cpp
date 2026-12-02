#include "trajectory_interface.h"

namespace nexus_trajectory
{

    void getP1P2(const Vec3 &from, const Vec3 &to, const double &offset, double &p1, double &p2)
    {
        p2 = offset;
        double diff_z = to[2] - from[2];

        if (diff_z > 0)
        {
            p1 = offset + diff_z;
        }
        else
        {
            p1 = offset;
        }

        double diff;
        diff = from[2] + p1 + (codian_td4_kinematics::Z_tw);
        if (diff > 0)
            p1 = p1 - diff;

        diff = to[2] + p2 + (codian_td4_kinematics::Z_tw);
        if (diff > 0)
            p2 = p2 - diff;

        if ((p1 < 0) || (p2 < 0))
        {
            throw std::logic_error("p1 or p2 should never be less than zero");
        }
    }

    void getRegularSpline(std::vector<Vec3> &control_points, const Vec3 &from, const Vec3 &to)
    {

        control_points.clear();
        control_points.push_back(from);

        if (to[2] < from[2])
        {
            control_points.push_back(Vec3(to[0], to[1], from[2]));
            double dz = to[2] - (to[2] - from[2]) * 0.1;
            control_points.push_back(Vec3(to[0], to[1], dz));
        }
        else
        {
            double dz = to[2] - (to[2] - from[2]) * 0.1;
            control_points.push_back(Vec3(from[0], from[1], dz));
            control_points.push_back(Vec3(from[0], from[1], to[2]));
        }

        control_points.push_back(Vec3(to[0], to[1], to[2]));
    }

    void getRegularParabolic(std::vector<Vec3> &control_points, const Vec3 &from, const Vec3 &to, double offset)
    {

        control_points.clear();

        if (offset < 0)
        {
            throw std::logic_error("parabolic offset should never be less than zero!");
        }

        double p1, p2;
        getP1P2(from, to, offset, p1, p2);
        control_points.push_back(Vec3(from[0], from[1], from[2]));
        double dz = p1 * 0.1;
        control_points.push_back(Vec3(from[0], from[1], from[2] + dz));
        control_points.push_back(Vec3(from[0], from[1], from[2] + p1));
        dz = p2 * 0.1;
        control_points.push_back(Vec3(to[0], to[1], to[2] + p2));
        control_points.push_back(Vec3(to[0], to[1], to[2] + dz));
        control_points.push_back(Vec3(to[0], to[1], to[2]));
    }

}
