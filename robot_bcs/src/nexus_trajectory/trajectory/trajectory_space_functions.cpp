#include "trajectory_interface.h"

namespace nexus_trajectory
{

    void TrajectoryInterface::linspace_function(Trajectory &trajectory, const Vec3 &start, const Vec3 &end, const int resolution)
    {

        trajectory.c_positions.clear();
        linspace(trajectory, start, end, resolution);
        trajectory.spline_final_position.emplace(trajectory.c_positions.back());
    }

}