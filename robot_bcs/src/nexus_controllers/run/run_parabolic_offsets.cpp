#include "trajectory_interface.h"

void getControlPoints(double x1s, double y1s, double z1s, double x2s, double y2s, double z2s, double parabolic_offset, std::vector<Vec3> &control_points)
{
    control_points.clear();
    double diff_z = z2s - z1s;

    double p1;
    double p2 = parabolic_offset;

    if (diff_z > 0)
    {
        p1 = parabolic_offset + diff_z;
    }
    else
    {
        p1 = parabolic_offset;
    }

    double diff;
    diff = z1s + p1 + codian_td4_kinematics::Z_tw;
    if (diff > 0)
        p1 = p1 - diff;

    diff = z2s + p2 + codian_td4_kinematics::Z_tw;
    if (diff > 0)
        p2 = p2 - diff;

    control_points.push_back(Vec3(x1s, y1s, z1s));
    control_points.push_back(Vec3(x1s, y1s, z1s + p1));
    control_points.push_back(Vec3(x2s, y2s, z2s + p2));
    control_points.push_back(Vec3(x2s, y2s, z2s));
}

int main()
{
    double x1s, y1s, z1s;
    double x2s, y2s, z2s;
    std::vector<Vec3> control_points;

    x1s = 0;
    y1s = 0;
    z1s = -0.566;

    x2s = 0;
    y2s = 0;
    z2s = -0.566;

    getControlPoints(x1s, y1s, z1s, x2s, y2s, z2s, 0.075, control_points);

    std::cout << "for " << z1s << " to " << z2s << '\n';
    std::cout << "control points" << '\n';

    for (const auto i : control_points)
    {
        std::cout << i << '\n';
    }
}