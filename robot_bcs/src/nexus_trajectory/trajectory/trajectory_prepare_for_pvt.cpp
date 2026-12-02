#include "trajectory_interface.h"

namespace nexus_trajectory
{

    double getIncrementalTravel(const std::vector<Vec3> &positions)
    {
        double elapsed = 0.0;
        for (size_t i = 1; i < positions.size(); i++)
        {
            elapsed += (positions[i][0] - positions[i - 1][0]);
        }
        return elapsed;
    }

    double getIncrementalTravel(const std::vector<double> &positions)
    {
        double elapsed = 0.0;
        for (size_t i = 1; i < positions.size(); i++)
        {
            elapsed += (positions[i] - positions[i - 1]);
        }
        return elapsed;
    }

    double getCumulativeTravel(const std::vector<Vec3> &positions)
    {
        double elapsed = 0.0;
        for (size_t i = 0; i < positions.size(); i++)
        {
            elapsed += positions[i][0];
        }
        return elapsed;
    }

    double getCumulativeTravel(const std::vector<double> &positions)
    {
        double elapsed = 0.0;
        for (size_t i = 0; i < positions.size(); i++)
        {
            elapsed += positions[i];
        }
        return elapsed;
    }

    double getIncrementalTime(const std::vector<double> &times)
    {
        return times.back();
    }

    double getCumulativeTime(const std::vector<double> &times)
    {
        double elapsed = 0.0;
        for (size_t i = 0; i < times.size(); i++)
        {
            elapsed += times[i];
        }
        return elapsed;
    }

    bool checkUpperBoundary(const std::vector<double> &times)
    {
        for (size_t i = 0; i < times.size(); i++)
        {
            if (times[i] > 255)
                return false;
        }
        return true;
    }

    bool TrajectoryInterface::prepare_for_pvt_function(Trajectory &trajectory, PVT_RESULT &pvt_result)
    {

        assert(trajectory.times.size() > 1);

        size_t c_pos_size = trajectory.c_positions.size();
        size_t j_pos_size = trajectory.j_positions.size();

        size_t c_vel_size = trajectory.c_velocities.size();
        size_t j_vel_size = trajectory.j_velocities.size();

        size_t g_pos_size = trajectory.g_positions.size();
        size_t g_vel_size = trajectory.g_velocities.size();

        size_t time_size = trajectory.times.size();

        Vec3 initial_position;

        if (j_pos_size)
        {
            assert(j_pos_size > 1);
            assert(time_size == j_pos_size);
            assert(time_size == j_vel_size);
            initial_position = trajectory.j_positions[0];
        }

        double initial_g_position;
        if (g_pos_size)
        {
            assert(g_pos_size > 1);
            assert(time_size == g_pos_size);
            assert(time_size == g_vel_size);
            initial_g_position = trajectory.g_positions[0];
        }

        // TODO, do these checks if built in debug mode.
        /*
        double initial_total;
        if (j_pos_size)
        {
            initial_total = getIncrementalTravel(trajectory.j_positions);
        }
        else if (g_pos_size)
        {
            initial_total = getIncrementalTravel(trajectory.g_positions);
        }

        double initial_t = getIncrementalTime(trajectory.times);
        */

        while (true)
        {
            typename std::vector<Vec3>::reverse_iterator p_c_it = trajectory.c_positions.rbegin();
            typename std::vector<Vec3>::reverse_iterator p_v_it = trajectory.c_velocities.rbegin();
            typename std::vector<Vec3>::reverse_iterator p_j_it = trajectory.j_positions.rbegin();
            typename std::vector<Vec3>::reverse_iterator v_j_it = trajectory.j_velocities.rbegin();
            typename std::vector<double>::reverse_iterator p_g_it = trajectory.g_positions.rbegin();
            typename std::vector<double>::reverse_iterator v_g_it = trajectory.g_velocities.rbegin();

            std::vector<double>::reverse_iterator t_it = trajectory.times.rbegin();

            bool done = true;
            while (t_it != trajectory.times.rend())
            {
                if (!(std::next(t_it) == trajectory.times.rend()))
                {
                    if ((((*t_it) - (*(std::next(t_it)))) * 1000 <= 4))
                    {

                        std::advance(t_it, 1);
                        trajectory.times.erase(std::next(t_it).base());

                        if (c_pos_size)
                        {
                            std::advance(p_c_it, 1);
                            trajectory.c_positions.erase(std::next(p_c_it).base());
                        }

                        if (c_vel_size)
                        {
                            std::advance(p_v_it, 1);
                            trajectory.c_velocities.erase(std::next(p_v_it).base());
                        }

                        if (j_pos_size)
                        {
                            std::advance(p_j_it, 1);
                            trajectory.j_positions.erase(std::next(p_j_it).base());
                        }

                        if (j_vel_size)
                        {
                            std::advance(v_j_it, 1);
                            trajectory.j_velocities.erase(std::next(v_j_it).base());
                        }

                        if (g_pos_size)
                        {
                            std::advance(p_g_it, 1);
                            trajectory.g_positions.erase(std::next(p_g_it).base());
                        }

                        if (g_vel_size)
                        {
                            std::advance(v_g_it, 1);
                            trajectory.g_velocities.erase(std::next(v_g_it).base());
                        }

                        done = false;
                    }
                }

                ++t_it;
                if (c_pos_size)
                    ++p_c_it;
                if (c_vel_size)
                    ++p_v_it;
                if (j_pos_size)
                    ++p_j_it;
                if (j_vel_size)
                    ++v_j_it;
                if (g_pos_size)
                    ++p_g_it;
                if (g_vel_size)
                    ++v_g_it;
            }

            if (done)
                break;
        }

        c_pos_size = trajectory.c_positions.size();
        j_pos_size = trajectory.j_positions.size();

        c_vel_size = trajectory.c_velocities.size();
        j_vel_size = trajectory.j_velocities.size();

        g_pos_size = trajectory.g_positions.size();
        g_vel_size = trajectory.g_velocities.size();

        time_size = trajectory.times.size();

        if (j_pos_size)
        {
            assert(time_size == j_pos_size);
        }

        if (j_vel_size)
        {
            assert(time_size == j_vel_size);
        }

        if (g_pos_size)
        {
            assert(time_size == g_pos_size);
        }
        if (g_vel_size)
        {
            assert(time_size == g_vel_size);
        }

        if (j_pos_size)
        {
            Vec3 current_initial_position = trajectory.j_positions[0];

            if (current_initial_position == initial_position)
            {

                for (size_t i = time_size - 1; i > 0; i--)
                {
                    trajectory.j_positions[i] = trajectory.j_positions[i] - trajectory.j_positions[i - 1];
                    trajectory.times[i] = (trajectory.times[i] - trajectory.times[i - 1]) * 1000;

                    if (g_pos_size)
                    {
                        trajectory.g_positions[i] = trajectory.g_positions[i] - trajectory.g_positions[i - 1];
                    }
                }

                if (c_pos_size)
                    trajectory.c_positions.erase(trajectory.c_positions.begin());

                if (c_vel_size)
                    trajectory.c_velocities.erase(trajectory.c_velocities.begin());

                if (j_pos_size)
                    trajectory.j_positions.erase(trajectory.j_positions.begin());

                if (j_vel_size)
                    trajectory.j_velocities.erase(trajectory.j_velocities.begin());

                if (g_pos_size)
                    trajectory.g_positions.erase(trajectory.g_positions.begin());

                if (g_vel_size)
                    trajectory.g_velocities.erase(trajectory.g_velocities.begin());

                trajectory.times.erase(trajectory.times.begin());
            }
            else
            {

                for (size_t i = time_size - 1; i > 0; i--)
                {
                    trajectory.j_positions[i] = trajectory.j_positions[i] - trajectory.j_positions[i - 1];
                    trajectory.times[i] = (trajectory.times[i] - trajectory.times[i - 1]) * 1000;
                    if (g_pos_size)
                    {
                        trajectory.g_positions[i] = trajectory.g_positions[i] - trajectory.g_positions[i - 1];
                    }
                }

                trajectory.times[0] = trajectory.times[0] * 1000;
                trajectory.j_positions[0] = trajectory.j_positions[0] - initial_position;

                if (g_pos_size)
                {
                    trajectory.g_positions[0] = trajectory.g_positions[0] - initial_g_position;
                }
            }
        }
        else if (g_pos_size)
        {
            double current_initial_position = trajectory.g_positions[0];

            if (current_initial_position == initial_g_position)
            {
                for (size_t i = time_size - 1; i > 0; i--)
                {
                    trajectory.g_positions[i] = trajectory.g_positions[i] - trajectory.g_positions[i - 1];
                    trajectory.times[i] = (trajectory.times[i] - trajectory.times[i - 1]) * 1000;
                }

                if (c_pos_size)
                    trajectory.c_positions.erase(trajectory.c_positions.begin());

                if (c_vel_size)
                    trajectory.c_velocities.erase(trajectory.c_velocities.begin());

                if (j_pos_size)
                    trajectory.j_positions.erase(trajectory.j_positions.begin());

                if (j_vel_size)
                    trajectory.j_velocities.erase(trajectory.j_velocities.begin());

                if (g_pos_size)
                    trajectory.g_positions.erase(trajectory.g_positions.begin());

                if (g_vel_size)
                    trajectory.g_velocities.erase(trajectory.g_velocities.begin());

                trajectory.times.erase(trajectory.times.begin());
            }
            else
            {

                for (size_t i = time_size - 1; i > 0; i--)
                {
                    trajectory.g_positions[i] = trajectory.g_positions[i] - trajectory.g_positions[i - 1];
                    trajectory.times[i] = (trajectory.times[i] - trajectory.times[i - 1]) * 1000;
                }

                trajectory.times[0] = trajectory.times[0] * 1000;
                trajectory.g_positions[0] = trajectory.g_positions[0] - initial_g_position;
            }
        }

        if (!checkUpperBoundary(trajectory.times))
        {
            ROS_ERROR("[prepare_for_pvt_function]: Upper Boundary violated! Increase resolution or speed up trajectory");
            pvt_result = PVT_RESULT::UPPER_BOUNDARY;
            return false;
        }

        if (!(j_pos_size || g_pos_size))
        {
            ROS_ERROR("[prepare_for_pvt_function]: Empty Trajectory! Trajectory Too Small..");
            pvt_result = PVT_RESULT::EMPTY;
            return false;
        }

        /*
        double final_total;
        if (j_pos_size)
            final_total = getCumulativeTravel(trajectory.j_positions);
        else if (g_pos_size)
            final_total = getCumulativeTravel(trajectory.g_positions);

        double final_t = getCumulativeTime(trajectory.times);

        assert (fabs(final_total - initial_total) < 1e-2);
        assert (fabs(final_t/1000 - initial_t) < 1e-2);
        */
        pvt_result = PVT_RESULT::NONE;
        return true;
    }

}
