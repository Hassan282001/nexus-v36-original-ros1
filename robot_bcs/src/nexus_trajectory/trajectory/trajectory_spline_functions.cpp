#include "trajectory_interface.h"

namespace nexus_trajectory
{

    void TrajectoryInterface::spline_function(Trajectory &trajectory, const std::vector<Vec3> &control_points, const int resolution)
    {

        assert(control_points.size() > 0);
        m_spline_curve->set_ctrl_points(control_points);
        trajectory.clear();

        for (int i = 0; i < resolution; ++i)
        {
            Vec3 p = m_spline_curve->eval_f(double(i) / double(resolution - 1));
            trajectory.c_positions.push_back(p);
        }

        trajectory.spline_final_position.emplace(trajectory.c_positions.back());
    }

}
