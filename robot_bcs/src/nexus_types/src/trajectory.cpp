#include "trajectory.h"

namespace nexus_types
{

    Trajectory::Trajectory()
    {
    }

    void Trajectory::clear()
    {
        c_positions.clear();
        j_positions.clear();
        c_velocities.clear();
        j_velocities.clear();
        times.clear();
        g_positions.clear();
        g_velocities.clear();
        spline_final_position.reset();
        total_final_position.reset();
        spline_duration.reset();
        total_duration.reset();
    }

    bool Trajectory::hasSplinePosition() const
    {
        return spline_final_position.has_value();
    }

    bool Trajectory::hasFinalPosition() const
    {
        return total_final_position.has_value();
    }

    bool Trajectory::hasSplineDuration() const
    {
        return spline_duration.has_value();
    }

    bool Trajectory::hasTotalDuration() const
    {
        return total_duration.has_value();
    }

    bool Trajectory::hasGripperDuration() const
    {
        return gripper_duration.has_value();
    }

    Vec3 Trajectory::getSplinePosition() const
    {
        assert(spline_final_position.has_value());
        return spline_final_position.value();
    }

    Vec3 Trajectory::getFinalPosition() const
    {
        assert(total_final_position.has_value());
        return total_final_position.value();
    }

    double Trajectory::getSplineDuration() const
    {
        assert(spline_duration.has_value());
        return spline_duration.value();
    }

    double Trajectory::getTotalDuration() const
    {
        assert(total_duration.has_value());
        return total_duration.value();
    }

    double Trajectory::getGripperDuration() const
    {
        assert(gripper_duration.has_value());
        return gripper_duration.value();
    }

}
