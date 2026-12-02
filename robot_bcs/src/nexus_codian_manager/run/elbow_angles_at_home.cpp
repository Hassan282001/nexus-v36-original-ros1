#include "kinematics.hpp"
#include "vec_types/vec.h"
#include <math.h>
using namespace codian_td4_kinematics;

int main()
{
    TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>());

    Vec3 joints = {0, 0, 0};
    Vec3 pose;

    codian.forward_kinematics(joints, pose);
    std::cout << "pose" << '\n';

    std::cout << pose << '\n';

    Vec3 p0 = pose + Vec3(-SP_b / 2, 0, 0);
    Vec3 p1 = pose + Vec3(0, SP_b / 2, 0);
    Vec3 p2 = pose + Vec3(0, -SP_b / 2, 0);

    double x1, y1, z1, x2, y2, z2, x3, y3, z3;
    std::vector<Vec3> out;
    codian.get_elbow_points(joints, out);

    Vec3 e0 = out[0];
    Vec3 e1 = out[1];
    Vec3 e2 = out[2];

    std::cout << "e0" << '\n';
    std::cout << e0 << '\n';
    std::cout << "e1" << '\n';
    std::cout << e1 << '\n';
    std::cout << "e2" << '\n';
    std::cout << e2 << '\n';

    Vec3 b0 = p0 - e0;
    Vec3 b1 = p1 - e1;
    Vec3 b2 = p2 - e2;

    double bdot0 = b0.dot(-e0);
    double bdot1 = b1.dot(-e1);
    double bdot2 = b2.dot(-e2);

    double a0 = bdot0 / (b0.norm() * e0.norm());
    double a1 = bdot1 / (b1.norm() * e1.norm());
    double a2 = bdot2 / (b2.norm() * e2.norm());

    std::cout << "a0" << '\n';
    std::cout << acos(a0) << '\n';

    std::cout << "a1" << '\n';
    std::cout << acos(a1) << '\n';

    std::cout << "a2" << '\n';
    std::cout << acos(a2) << '\n';
}