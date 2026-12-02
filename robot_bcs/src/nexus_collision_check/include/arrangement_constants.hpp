#ifndef ARRANGEMENT_CONSTANTS_H_
#define ARRANGEMENT_CONSTANTS_H_

#include <math.h>
#include <stdlib.h>
#include <eigen3/Eigen/Dense>
#include <vector>
#include "vec_types/vec.h"
#include "kinematics_constants.hpp"

const std::vector<Eigen::Matrix4d> real_bases = []
{
    Eigen::Matrix4d matrix;
    std::vector<Eigen::Matrix4d> bases;
    matrix << 0.0, 1.0, 0.0, 3.8712,
        -1.0, 0.0, 0.0, -0.68827, // + codian_td4_kinematics::SB_b/4.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0;
    bases.push_back(matrix);
    matrix << 1.0, 0.0, 0.0, 4.4212, // - codian_td4_kinematics::SB_b/4.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0;
    bases.push_back(matrix);
    matrix << 0.0, -1.0, 0.0, 3.8712,
        1.0, 0.0, 0.0, 0.68827, // - codian_td4_kinematics::SB_b/4.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0;
    bases.push_back(matrix);
    return bases;
}();

const double safe_dist_link_arr = 0.11; // safe distance between links
const double safe_dist_EE_arr = 0.225;    // safe distance between links

#endif
