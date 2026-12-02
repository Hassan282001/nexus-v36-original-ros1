#include "linspace.h"

void linspace(nexus_types::Trajectory &trajectory, const Vec3 &start_in, const Vec3 &end_in, int num_in)
{

    if (num_in == 0)
    {
        return;
    }

    if (num_in == 1)
    {
        trajectory.c_positions.push_back(start_in);
        return;
    }

    Vec3 delta = (end_in - start_in) / (num_in - 1);

    for (int i = 0; i < num_in - 1; ++i)
    {
        trajectory.c_positions.push_back(start_in + (delta * i));
    }

    trajectory.c_positions.push_back(end_in);
    return;
}
