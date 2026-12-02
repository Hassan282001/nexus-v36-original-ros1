#include "kinematics.hpp"
#include "vec_types/vec.h"
#include <math.h>
#include <fstream>
using namespace codian_td4_kinematics;

std::vector<double> linspace(const double &start_in, const double &end_in, int num_in)
{
    std::vector<double> out;

    if (num_in == 0)
    {
        return out;
    }

    if (num_in == 1)
    {
        out.push_back(start_in);
        return out;
    }

    double delta = (end_in - start_in) / (num_in - 1);

    for (int i = 0; i < num_in - 1; ++i)
    {
        out.push_back(start_in + (delta * i));
    }

    out.push_back(end_in);

    return out;
}

int main()
{
    TD4_Codian td4 = TD4_Codian(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>(), false);

    Vec3 pose_init, joints;

    std::vector<double> xrange = linspace(-0.45, 0.45, 100);
    std::vector<double> yrange = linspace(-0.45, 0.45, 100);
    std::vector<double> zrange = linspace(-0.4, -1, 100);

    std::ofstream myfile;
    myfile.open("valid.txt");

    for (size_t i = 0; i < xrange.size(); i++)
    {
        for (size_t j = 0; j < yrange.size(); j++)
        {
            for (size_t k = 0; k < zrange.size(); k++)
            {
                pose_init[0] = xrange[i];
                pose_init[1] = yrange[j];
                pose_init[2] = zrange[k];

                TD4_Codian::INVERSE_KINEMATIC_RESULT res =  td4.inverse_kinematics(pose_init, joints);

                if (res == TD4_Codian::INVERSE_KINEMATIC_RESULT::SUCCESS)
                {
                    myfile << pose_init[0] << ' ' << pose_init[1] << ' ' << pose_init[2] << '\n';
                }
            }
        }
    }

    myfile.close();

    return 0;
}