#include "trajectory_interface.h"

namespace nexus_trajectory
{

    bool TrajectoryInterface::impose_constant_twist(Trajectory &t, const Eigen::VectorXd &finalCVelocity, const int resolution, const double &time, const double &acc_time)
    {
        assert(time > 0);

        std::map<SIZEOPTION, bool> size_options;
        t.getSizeOption(size_options);

        std::vector<size_t> sizes;
        if (size_options[SIZEOPTION::C_POS])
            sizes.push_back(t.c_positions.size());
        if (size_options[SIZEOPTION::C_VEL])
            sizes.push_back(t.c_velocities.size());
        if (size_options[SIZEOPTION::J_POS])
            sizes.push_back(t.j_positions.size());
        if (size_options[SIZEOPTION::J_VEL])
            sizes.push_back(t.j_velocities.size());
        if (size_options[SIZEOPTION::G_POS])
            sizes.push_back(t.g_positions.size());
        if (size_options[SIZEOPTION::G_VEL])
            sizes.push_back(t.g_velocities.size());
        if (size_options[SIZEOPTION::T])
            sizes.push_back(t.times.size());

        bool eq = std::adjacent_find(sizes.begin(), sizes.end(), std::not_equal_to<size_t>()) == sizes.end();
        if (!eq)
            std::runtime_error("[TrajectoryInterface::impose_constant_twist]: Not all vectors are equal length");

        if (!(sizes.size()))
            std::runtime_error("[TrajectoryInterface::impose_constant_twist]: Empty trajectory");

        if (!size_options[SIZEOPTION::J_VEL])
            throw std::runtime_error("[TrajectoryInterface::impose_constant_twist]: j velocities empty");
        if (!size_options[SIZEOPTION::C_POS])
            throw std::runtime_error("[TrajectoryInterface::impose_constant_twist]: c positions empty");
        if (!size_options[SIZEOPTION::J_POS])
            throw std::runtime_error("[TrajectoryInterface::impose_constant_twist]: j positions empty");

        if (!(size_options[SIZEOPTION::C_VEL]))
        {
            for (int i = 0; i < sizes[0]; i++)
            {
                Vec3 p_d;
                td4_codian_->velocityForwardKinematics(t.c_positions[i], t.j_positions[i], p_d, t.j_velocities[i]);
                t.c_velocities.push_back(p_d);
            }
        }

        // modify final cartesian velocity;

        assert(finalCVelocity.size() != 0);
        assert(m_transform_initialized != 0);

        Eigen::VectorXd finalCDeltaVelocity = getDeltaTwist(finalCVelocity, true);

        Vec3 c_vel_end(finalCDeltaVelocity(3), finalCDeltaVelocity(4), finalCDeltaVelocity(5));

        t.c_velocities.back() = c_vel_end;
        td4_codian_->velocityInverseKinematics(t.c_positions.back(), t.j_positions.back(), t.c_velocities.back(), t.j_velocities.back());

        assert(acc_time < time);

        double dt = (time) / static_cast<double>(resolution);
        double at = time - acc_time;

        int a = 1;

        Vec3 diff = Vec3(0, 0, 0) - c_vel_end;
        Vec3 diff_div_acc_time = diff / acc_time;

        for (int i = sizes[0]; i < sizes[0] + resolution; i++)
        {
            if (size_options[SIZEOPTION::G_VEL])
                t.g_velocities.push_back(t.g_velocities.back());
            if (size_options[SIZEOPTION::G_POS])
                t.g_positions.push_back(t.g_positions.back());
            if (size_options[SIZEOPTION::T])
                t.times.push_back(t.times.back() + dt);

            Vec3 before_v = t.c_velocities.back();
            double ti = a * dt;
            if (ti > at)
                t.c_velocities.push_back(diff_div_acc_time * (ti - at) + c_vel_end);
            else
                t.c_velocities.push_back(c_vel_end);

            Vec3 after_v = t.c_velocities.back();

            Vec3 diff_v = (after_v + before_v) / 2;
            t.c_positions.push_back(t.c_positions.back() + dt * diff_v);

            Vec3 j;
            TD4_Codian::INVERSE_KINEMATIC_RESULT res = td4_codian_->inverse_kinematics(t.c_positions.back(), j, true);
            if (res != TD4_Codian::INVERSE_KINEMATIC_RESULT::SUCCESS)
            {
                return false;
            }

            t.j_positions.push_back(j);

            Vec3 j_d;
            td4_codian_->velocityInverseKinematics(t.c_positions.back(), t.j_positions.back(), t.c_velocities.back(), j_d);
            t.j_velocities.push_back(j_d);

            a++;
        }

        t.total_final_position.emplace(t.c_positions.back());
        t.total_duration.emplace(t.times.back());

        return true;
    }

}
