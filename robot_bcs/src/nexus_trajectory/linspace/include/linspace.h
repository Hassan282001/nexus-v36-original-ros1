#ifndef LINSPACE_HPP_
#define LINSPACE_HPP_

#include <iostream>
#include <vector>
#include "trajectory.h"
#include "vec_types/vec.h"

void linspace(nexus_types::Trajectory &trajectory, const Vec3 &start_in, const Vec3 &end_in, int num_in);

#endif