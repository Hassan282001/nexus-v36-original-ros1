#include "trajectory_interface.h"

namespace nexus_trajectory
{

    bool TrajectoryInterface::inverse_kinematic_function(nexus_types::Trajectory &trajectory, bool check_wa, TD4_Codian::INVERSE_KINEMATIC_RESULT& res)
    {
        trajectory.j_positions.clear();
        trajectory.j_positions.resize(trajectory.c_positions.size());

        for (size_t i = 0; i < trajectory.c_positions.size(); i++)
        {
            Vec3 joints;
            res = td4_codian_->inverse_kinematics(trajectory.c_positions[i], joints, check_wa);
            
            if (!(res == TD4_Codian::INVERSE_KINEMATIC_RESULT::SUCCESS))
            {
                if (res == TD4_Codian::INVERSE_KINEMATIC_RESULT::KINEMATIC_ERROR) ROS_ERROR("[TrajectoryInterface::inverse_kinematic_function]: Failed to invert kinematics for %f %f %f", trajectory.c_positions[i][0], trajectory.c_positions[i][1], trajectory.c_positions[i][2]);
                return false;
            }

            trajectory.j_positions[i] = joints;
        }

        return true;
    }

    bool TrajectoryInterface::inverse_velocity_kinematic_function(nexus_types::Trajectory &trajectory)
    {

        trajectory.j_velocities.clear();
        size_t c_pos_size = trajectory.c_positions.size();
        size_t c_vel_size = trajectory.c_velocities.size();
        size_t j_pos_size = trajectory.j_positions.size();
        assert(c_pos_size);
        assert(c_pos_size == c_vel_size);
        assert(c_pos_size == j_pos_size);

        trajectory.j_velocities.resize(c_pos_size);

        for (size_t i = 0; i < c_pos_size; i++)
        {
            td4_codian_->velocityInverseKinematics(trajectory.c_positions[i], trajectory.j_positions[i], trajectory.c_velocities[i], trajectory.j_velocities[i]);
        }

        return true;
    }

}
