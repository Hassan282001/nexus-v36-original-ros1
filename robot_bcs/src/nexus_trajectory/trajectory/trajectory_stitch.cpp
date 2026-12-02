#include "trajectory_interface.h"

namespace nexus_trajectory
{

    bool TrajectoryInterface::stitch_trajectories(Trajectory &A, Trajectory &B)
    {

        (*A.total_duration) += (*B.total_duration);
        assert(B.hasFinalPosition());
        (*A.total_final_position) = (*B.total_final_position);

        B.c_positions.erase(B.c_positions.begin());
        B.j_positions.erase(B.j_positions.begin());
        B.j_velocities.erase(B.j_velocities.begin());
        B.times.erase(B.times.begin());

        B.c_velocities.clear();

        A.c_velocities.clear();

        A.c_positions.insert(A.c_positions.end(), B.c_positions.begin(), B.c_positions.end());
        A.j_positions.insert(A.j_positions.end(), B.j_positions.begin(), B.j_positions.end());
        A.j_velocities.insert(A.j_velocities.end(), B.j_velocities.begin(), B.j_velocities.end());

        double l_t = A.times.back();
        for (auto &t : B.times)
        {
            t += l_t;
        }

        A.times.insert(A.times.end(), B.times.begin(), B.times.end());

        if (A.g_positions.size())
        {
            for (int i = A.g_positions.size(); i < A.c_positions.size(); i++)
            {
                A.g_positions.push_back(A.g_positions.back());
                A.g_velocities.push_back(A.g_velocities.back());
            }
        }
    }
}