#include "codian_manager.h"
#include "vec_types/vec.h"
#include <iostream>
#include <math.h>
#include <vector>
#include <limits>
using namespace codian_td4_kinematics;

int main()
{
    std::vector<double> degreesVector;
    for (int i = 0; i < 360; ++i) {
        degreesVector.push_back(i * M_PI / 180);
    }

    TD4_Codian codian = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), false);

    double min_joint[3] = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    double max_joint[3] = {std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};

    for (double z = -0.57; z >= -1.0; z -= 0.01)
    {
        for (const auto angle : degreesVector)
        {
            double rad = getRadius(angle);
            double x = rad * 0.99 * cos(angle);
            double y = rad * 0.99 * sin(angle);

            if (codian.workspace_limit_interface(x, y, z, 0.0))
            {
                Vec3 pose = {x, y, z};
                Vec3 joints;

                TD4_Codian::INVERSE_KINEMATIC_RESULT res = codian.inverse_kinematics(pose, joints);
                if (res != TD4_Codian::INVERSE_KINEMATIC_RESULT::SUCCESS)
                {
                    std::cout << "unsuccesful inverse kinematics: " << pose << '\n';
                }
                else
                {
                    std::cout << joints[0] << ' ' << joints[1] << ' ' << joints[2] << '\n';
                    for (int i = 0; i < 3; ++i)
                    {
                        if (joints[i] < min_joint[i]) min_joint[i] = joints[i];
                        if (joints[i] > max_joint[i]) max_joint[i] = joints[i];
                    }
                }
            }
            else
            {
               // std::cout << "outside working area for " << x << ' ' << y << ' ' << z << '\n';
            }
        }
    }

    std::cout << "Minimum joint values (in degrees): " 
            << min_joint[0] * 180 / M_PI << ", " 
            << min_joint[1] * 180 / M_PI << ", " 
            << min_joint[2] * 180 / M_PI << '\n';

    std::cout << "Maximum joint values (in degrees): " 
            << max_joint[0] * 180 / M_PI << ", " 
            << max_joint[1] * 180 / M_PI << ", " 
            << max_joint[2] * 180 / M_PI << '\n';
    return 1;
}
