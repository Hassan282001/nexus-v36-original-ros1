#include "trajectory_interface.h"

#define RTOL 0.01

void linspace(std::vector<double> &vec, double start_in, double end_in, int num_in)
{

    if (num_in == 0)
    {
        return;
    }

    if (num_in == 1)
    {
        vec.push_back(start_in);
        return;
    }

    double delta = (end_in - start_in) / (num_in - 1);

    for (int i = 0; i < num_in - 1; ++i)
    {
        vec.push_back(start_in + (delta * i));
    }

    vec.push_back(end_in);
    return;
}

namespace nexus_trajectory
{

    // https://smartech.gatech.edu/bitstream/handle/1853/44347/KunzRSS12-Trajectories.pdf
    bool TrajectoryInterface::optimal_trajectory_function(Trajectory &trajectory,
                                                          std::vector<double> &max_velocity, std::vector<double> &max_acceleration, const int resolution)
    {

        int N;

        N = trajectory.j_positions.size();

        assert(N);
        std::list<Eigen::VectorXd> waypoints;

        for (size_t i = 0; i < N; i++)
        {

            Eigen::VectorXd waypoint(3);
            waypoint << trajectory.j_positions[i][0], trajectory.j_positions[i][1], trajectory.j_positions[i][2];
            waypoints.push_back(waypoint);
        }

        Eigen::VectorXd maxAcceleration(3);
        maxAcceleration << max_acceleration[0], max_acceleration[1], max_acceleration[2];
        Eigen::VectorXd maxVelocity(3);
        maxVelocity << max_velocity[0], max_velocity[1], max_velocity[2];

        std::unique_ptr<optimal_trajectory::OptimalTrajectory> opt_trajectory;

        try
        {
            opt_trajectory = std::make_unique<optimal_trajectory::OptimalTrajectory>(optimal_trajectory::Path(waypoints, 0.0), maxVelocity, maxAcceleration);
        }
        catch (std::exception &e)
        {
            ROS_ERROR_STREAM("Exception with OptimalTrajectory: " << e.what());
            return false;
        }

        if (opt_trajectory->isValid())
        {

            trajectory.times.clear();

            trajectory.j_positions.clear();
            trajectory.j_velocities.clear();

            double duration = opt_trajectory->getDuration();
            double increment = duration / resolution;

            std::vector<double> durations;
            linspace(durations, 0.0, duration, resolution);

            for (const auto &t : durations)
            {

                trajectory.j_positions.push_back(Vec3(opt_trajectory->getPosition(t)[0], opt_trajectory->getPosition(t)[1], opt_trajectory->getPosition(t)[2]));
                trajectory.j_velocities.push_back(Vec3(opt_trajectory->getVelocity(t)[0], opt_trajectory->getVelocity(t)[1], opt_trajectory->getVelocity(t)[2]));
                trajectory.times.push_back(t);
            }

            assert(trajectory.times.back() == duration);
        }
        else
        {

            return false;
        }

        trajectory.spline_final_position.emplace(trajectory.c_positions.back());
        trajectory.spline_duration.emplace(trajectory.times.back());

        trajectory.total_final_position.emplace(trajectory.c_positions.back());
        trajectory.total_duration.emplace(trajectory.times.back());

        return true;
    }

}
