#include "kinematics.hpp"
#include "vec_types/vec.h"
#include <math.h>
using namespace codian_td4_kinematics;

int main()
{
    TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), true);

    Vec3 joints = {1.53589, 1.53589, 1.53589};
    Vec3 pose;
    std::cout << "joints" << '\n';
    std::cout << joints << '\n';

    codian.forward_kinematics(joints, pose);
    std::cout << "pose" << '\n';
    std::cout << pose << '\n';

    return 1;
}