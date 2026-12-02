#include "trajectory_interface.h"

namespace nexus_trajectory
{
    static constexpr double c_plus = (180.0 / 360.0) + (sqrt(10800) / 360.0);
    static constexpr double c_minus = (180.0 / 360.0) - (sqrt(10800) / 360.0);

    static constexpr double pow_c_plus_2 = pow(c_plus, 2);
    static constexpr double pow_c_minus_2 = pow(c_minus, 2);
    static constexpr double pow_c_plus_2_mul_180 = pow(c_plus, 2) * 180;
    static constexpr double pow_c_minus_2_mul_180 = pow(c_minus, 2) * 180;
    static constexpr double pow_c_plus_3_mul_120 = 120 * (pow(c_plus, 3));
    static constexpr double pow_c_minus_3_mul_120 = 120 * (pow(c_minus, 3));
    static constexpr double c_minus_mul_60 = 60 * c_minus;
    static constexpr double c_plus_mul_60 = 60 * c_plus;

    static constexpr double T_2_plus_numerator = c_plus_mul_60 - pow_c_plus_2_mul_180 + pow_c_plus_3_mul_120;
    static constexpr double T_2_minus_numerator = (c_minus_mul_60 - pow_c_minus_2_mul_180 + pow_c_minus_3_mul_120);

    double CubicTimeScaling(const double &Tf, const double &t)
    {
        double timeratio = t / Tf;
        return 3 * pow(timeratio, 2) - 2 * pow(timeratio, 3);
    }

    double CubicTimeVelScaling(const double &Tf, const double &t)
    {
        return (6 * t / pow(Tf, 2)) - (6 * pow(t, 2) / pow(Tf, 3));
    }

    double CubicTimeAccScaling(const double &Tf, const double &t)
    {
        return (2 * (3.0 / pow(Tf, 2))) - (6 * (2.0 / pow(Tf, 3)) * t);
    }

    double QuinticTimeScaling(const double &Tf, const double &t)
    {
        double timeratio = 1.0 * t / Tf;
        return 10 * pow(timeratio, 3) - 15 * pow(timeratio, 4) + 6 * pow(timeratio, 5);
    }

    double QuinticTimeVelScaling(const double &Tf, const double &t)
    {
        return (3 * (10 / pow(Tf, 3)) * pow(t, 2)) + (4 * (-15 / pow(Tf, 4)) * pow(t, 3)) + (5 * (6 / pow(Tf, 5)) * pow(t, 4));
    }

    double QuinticTimeAccScaling(const double &Tf, const double &t)
    {
        return (6 * (10 / pow(Tf, 3)) * t) + (12 * (-15 / pow(Tf, 4)) * (pow(t, 2))) + (20 * (6 / pow(Tf, 5)) * pow(t, 3));
    }

    bool TrajectoryInterface::point_to_point_constant_gripper_function(Trajectory &trajectory, const double &thetastart, const double &thetaend, const double &Tf, const E_P2P_METHOD &method, const int index_start, const int index_end, const double &max_acceleration)
    {

        assert(Tf > 0);
        assert(index_end > index_start);

        int N = index_end - index_start + 1;

        bool p;

        trajectory.g_positions.clear();
        trajectory.g_velocities.clear();

        if (trajectory.times.size())
        {
            p = true;
            trajectory.g_positions.resize(trajectory.times.size());
            trajectory.g_velocities.resize(trajectory.times.size());
        }
        else
        {
            p = false;
            trajectory.g_positions.resize(N);
            trajectory.g_velocities.resize(N);
            trajectory.times.resize(N);
        }

        double timegap = Tf / (N - 1);

        double st, st_vel, st_acc;

        for (int i = index_start; i < index_start + N; ++i)
        {

            double t;

            if (p)
                t = trajectory.times[i] - trajectory.times[index_start];
            else
                t = timegap * static_cast<double>(i);

            if (method == E_P2P_METHOD::CUBIC)
            {
                st = CubicTimeScaling(Tf, t);
                st_vel = CubicTimeVelScaling(Tf, t);
                st_acc = CubicTimeAccScaling(Tf, t);
            }
            else if (method == E_P2P_METHOD::QUINTIC)
            {
                st = QuinticTimeScaling(Tf, t);
                st_vel = QuinticTimeVelScaling(Tf, t);
                st_acc = QuinticTimeAccScaling(Tf, t);
            }
            else
            {
                throw std::runtime_error("unsupported point to point method");
            }

            double pos;
            double vel;
            double acc;

            pos = st * thetaend + (1 - st) * thetastart;
            vel = st_vel * (thetaend - thetastart);
            acc = st_acc * (thetaend - thetastart);

            if (fabs(acc) > max_acceleration)
            {
                trajectory.g_positions.clear();
                trajectory.g_velocities.clear();
                ROS_ERROR("Maximum acceleration exceeded in point_to_point_constant_gripper_function with %f", acc);
                return false;
            }

            if (!p)
            {
                trajectory.times[i] = t;
            }

            trajectory.g_positions[i] = pos;
            trajectory.g_velocities[i] = vel;
        }

        for (int i = 0; i < index_start; ++i)
        {
            trajectory.g_positions[i] = trajectory.g_positions[index_start];
            trajectory.g_velocities[i] = trajectory.g_velocities[index_start];
        }

        for (int i = index_start + N; i < trajectory.g_positions.size(); ++i)
        {

            trajectory.g_positions[i] = trajectory.g_positions[index_start + N - 1];
            trajectory.g_velocities[i] = trajectory.g_velocities[index_start + N - 1];
        }

        trajectory.gripper_duration.emplace(trajectory.times.back());

        return true;
    }

    bool TrajectoryInterface::point_to_point_gripper_function(Trajectory &trajectory, const double &thetastart, const double &thetaend, const double &aMax, const E_P2P_METHOD &method, const int index_start, const int index_end)
    {

        double diff = thetaend - thetastart;

        if (diff == 0)
        {
            ROS_WARN("[TrajectoryInterface::point_to_point_gripper_function]: Theta difference is zero!");
            int N = index_end - index_start + 1;
            trajectory.g_positions.resize(N);
            trajectory.g_velocities.resize(N);
            for (int i = index_start; i < index_start + N; ++i)
            {
                trajectory.g_positions[i] = thetastart;
                trajectory.g_velocities[i] = 0;
            }
            return false;
        }

        double s_acceleration = aMax / diff;

        if (method == E_P2P_METHOD::CUBIC)
        {

            double Tf = sqrt(6 / s_acceleration);
            bool ret = point_to_point_constant_gripper_function(trajectory, thetastart, thetaend, Tf, method, index_start, index_end, aMax);
            return ret;
        }
        else if (method == E_P2P_METHOD::QUINTIC)
        {

            double T_2_plus = T_2_plus_numerator / s_acceleration;
            double T_2_minus = T_2_minus_numerator / s_acceleration;
            double Tf;

            if (T_2_plus > T_2_minus)
                Tf = T_2_plus;
            if (T_2_plus < T_2_minus)
                Tf = T_2_minus;
            if (T_2_plus == T_2_minus)
                Tf = T_2_minus;

            assert(Tf >= 0);

            Tf = sqrt(Tf);

            bool ret = point_to_point_constant_gripper_function(trajectory, thetastart, thetaend, Tf, method, index_start, index_end, aMax);
            return ret;
        }
    }

}
