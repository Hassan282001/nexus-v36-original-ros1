#ifndef THREE_SPHERES_H
#define THREE_SPHERES_H
#include <math.h>
#include <vector>
#include <iostream>
#include <numeric>
#include "linear_algebra_utility_functions.h"
#include "algebra_helper.hpp"

using namespace nexus_utility;

namespace codian_td4_kinematics
{
    // Find the intersection of three spheres
    // P1,P2,P3 are the centers, r1,r2,r3 are the radii
    // Implementaton based on Wikipedia Trilateration article.
    int trilaterate(const std::vector<double> &P1, const std::vector<double> &P2, const std::vector<double> &P3, const double &r1, const double &r2, const double &r3, std::vector<double> &p_12_a, std::vector<double> &p_12_b);

}
#endif