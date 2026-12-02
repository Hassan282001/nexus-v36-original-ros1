#include "kinematics.hpp"
#include "vec_types/vec.h"
#include <math.h>
using namespace codian_td4_kinematics;
#include "random_utility.hpp"
using namespace nexus_utility;

int main()
{
    TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), true);

    Vec3 pose = Vec3(0.1, 0, -0.7);
    Vec3 joints;
    codian.inverse_kinematics(pose, joints);
    Vec3 pose_d = Vec3(0.05, 0, 0);
    Vec3 joints_d;

    codian.velocityInverseKinematics(pose, joints, pose_d, joints_d);
    std::cout << "joints_d " << joints_d << '\n';

    return 1;
}