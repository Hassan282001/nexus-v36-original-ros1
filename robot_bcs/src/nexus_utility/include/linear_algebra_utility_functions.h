#include <vector>
#include <iostream>
#include <cmath>
#include "vec_types/vec.h"

namespace nexus_utility
{

    double point_line_distance(const std::vector<double> &pt, const std::vector<double> &b0, const std::vector<double> &b1);
    double point_line_distance(const Vec3 &ptv, const Vec3 &b0v, const Vec3 &b1v);
    double point_point_distance(const Vec3 &a0v, const Vec3 &b0v);
    double line_line_distance(const Vec3 &a0v, const Vec3 &a1v, const Vec3 &b0v, const Vec3 &b1v);

}