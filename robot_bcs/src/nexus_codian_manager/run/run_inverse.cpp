#include "kinematics.hpp"
#include "vec_types/vec.h"
#include <math.h>
using namespace codian_td4_kinematics;
#include "random_utility.hpp"
using namespace nexus_utility;

int main()
{
    TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), true);

    std::vector<Vec3> points;

    for (int i = 0; i < 10000000; i++)
    {
        points.push_back(Vec3(fRand(-0.45, 0.45), fRand(-0.45, 0.45), fRand(-0.5, -0.9)));
    }

    for (auto pose : points)
    {

        Vec3 joints;
        TD4_Codian::INVERSE_KINEMATIC_RESULT res = codian.inverse_kinematics(pose, joints);
        if (res != TD4_Codian::INVERSE_KINEMATIC_RESULT::SUCCESS)
        {

            // std::cout << "infeasible!" << '\n';
        }
        /*
        else
        {
            std::cout << "pose" << '\n';
            std::cout << pose << '\n';
            std::cout << "joints" << '\n';
            std::cout << joints << '\n';
        }
        */
    }

    /*
        std::vector<double> p1 = {0.1, 0.1, -0.75};
        std::vector<double> p2 = {0.1, -0.1, -0.75};
        std::vector<double> p3 = {-0.1, -0.0, -0.75};
        std::vector<double> p4 = {-0.1, 0.1, -0.75};
        */

    return 1;
}