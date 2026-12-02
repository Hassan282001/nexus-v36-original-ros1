#include "trajectory_interface.h"

namespace nexus_trajectory
{

    void ScrewTrajectoryWithTwist(std::vector<Vec3> &pos, std::vector<Vec3> &vel, std::vector<double> &time, const Eigen::MatrixXd &Xstart, const Eigen::MatrixXd &T, double Tf, int N, int method)
    {
        double timegap = Tf / (N - 1);

        time.clear();
        time.resize(N);

        pos.resize(N);
        vel.resize(N);

        double st;
        double st_dot;

        for (int i = 0; i < N; ++i)
        {
            if (method == 3)
            {
                st = mr::CubicTimeScaling(Tf, timegap * i);
                st_dot = mr::CubicTimeVelScaling(Tf, timegap * i);
            }
            else
            {
                st = mr::QuinticTimeScaling(Tf, timegap * i);
                st_dot = mr::QuinticTimeVelScaling(Tf, timegap * i);
            }

            Eigen::Vector3d p = (Xstart * mr::MatrixExp6(T * st)).block<3, 1>(0, 3);
            Eigen::Vector3d v = (Xstart * T * mr::MatrixExp6(T * st) * st_dot).block<3, 1>(0, 3);

            pos.at(i) = Vec3(p(0), p(1), p(2));
            vel.at(i) = Vec3(v(0), v(1), v(2));

            time.at(i) = timegap * i;
        }
    }

    Eigen::VectorXd TrajectoryInterface::getDeltaTwist(const Eigen::VectorXd &base_twist, bool invert)
    {
        int v = invert ? -1 : 1;
        return v * m_base_to_delta_transformation_inverse_adjoint * base_twist;
    }

    bool TrajectoryInterface::integrate_twist_function(Trajectory &trajectory, const Eigen::VectorXd &base_twist, const Vec3 &current_delta_gripper_point, const int resolution, const double &time)
    {
        assert(m_transform_initialized);
        assert(current_delta_gripper_point.dimension() == 3);
        assert(time > 0);

        Eigen::VectorXd delta_twist = getDeltaTwist(base_twist, true);

        std::vector<std::vector<Eigen::MatrixXd>> info;
        delta_twist *= time;

        trajectory.clear();

        Eigen::MatrixXd delta_pose = mr::RpToTrans(Eigen::Matrix3d::Identity(), Eigen::Vector3d(current_delta_gripper_point[0], current_delta_gripper_point[1], current_delta_gripper_point[2]));

        ScrewTrajectoryWithTwist(trajectory.c_positions, trajectory.c_velocities, trajectory.times, delta_pose, mr::VecTose3(delta_twist), time, resolution, 5);

        trajectory.total_final_position.emplace(trajectory.c_positions.back());
        trajectory.total_duration.emplace(trajectory.times.back());

        return true;
    }

}
