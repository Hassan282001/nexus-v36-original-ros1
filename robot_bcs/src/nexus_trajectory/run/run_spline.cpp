#include "vec_types/vec.h"
#include "trajectory_interface.h"
#include "kinematics_constants.hpp"

void printControlPoints(std::vector<Vec3> &control_points)
{
    std::cout << "control points" << '\n';
    for (auto i : control_points)
    {
        std::cout << i << '\n';
    }
}

Vec3 getCropToWeed(Vec3 crop_coordinate, Vec3 weed_coordinate)
{
    return weed_coordinate - crop_coordinate;
}

int checkKinematicallyCorrect(nexus_types::Trajectory &trajectory)
{
    std::shared_ptr<codian_td4_kinematics::TD4_Codian> td4_codian_;
    td4_codian_ = std::make_shared<codian_td4_kinematics::TD4_Codian>(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>());

    int a = 1;
    for (int i = 0; i < trajectory.j_positions.size(); i++)
    {
        a = td4_codian_->forward_kinematics(trajectory.j_positions[i], trajectory.c_positions[i]);
        if (a == 0)
            break;
    }

    return a;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "optimal_trajectory_run");

    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    std::shared_ptr<nexus_trajectory::TrajectoryInterface> m_trajectory_interface;
    m_trajectory_interface = std::make_shared<nexus_trajectory::TrajectoryInterface>("mid_delta_base_frame");
    m_trajectory_interface->preparteBaseDeltaTransformation();

    std::unordered_map<uint8_t, std::shared_ptr<EnDat21_EncoderValue>> m_converters;

    m_converters[0] = std::make_shared<EnDat21_EncoderValue>(3140120, 35, true);
    m_converters[1] = std::make_shared<EnDat21_EncoderValue>(6221899, 31, true);
    m_converters[2] = std::make_shared<EnDat21_EncoderValue>(23389830, 31, false);
    m_converters[3] = std::make_shared<EnDat21_EncoderValue>(-2023, 10, true);

    m_trajectory_interface->setConverterMap(m_converters);

    Vec3 from;
    Vec3 to;
    std::string file_name;
    uint8_t abort_condition;
    int resolution = 15;
    std::vector<Vec3> control_points;
    std::vector<TRAJECTORY_PROCESSING_ORDER> processing_order = {TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                 TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                 TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY};

    std::vector<double> max_velocity = {5.0, 5.0, 5.0};
    std::vector<double> max_acceleration = {5.0, 5.0, 5.0};

    m_trajectory_interface->setParameterizeConfig(max_velocity, max_acceleration, resolution);
    m_trajectory_interface->setExhaustiveDebug(false);
    m_trajectory_interface->setTimeDebug(false);

    m_trajectory_interface->checkWorkingArea(true);

    int num_fail = 0;
    int num_succ = 0;
    int num_optimal_fail = 0;
    from = Vec3(0.0, 0.0, -0.65);
    int N = 50;
    double t_accm = 0;
    for (int i = 0; i < N; i++)
    {
        for (int j = 0; j < N; j++)
        {
            double x = -0.4 + (0.8 / N) * i;
            double y = -0.4 + (0.8 / N) * j;

            to = Vec3(x, y, -0.78);

            nexus_trajectory::getRegularSpline(control_points, from, to);

            m_trajectory_interface->setSplineConfig(control_points, resolution);

            file_name = "/home/nexus/trajectory/Sshape" + std::to_string(i) + "_" + std::to_string(j) + ".txt";
            m_trajectory_interface->setDebugFileName(file_name);
            ros::Time n = ros::Time::now();
            nexus_types::Trajectory trajectory;
            bool ret = m_trajectory_interface->get_trajectory(trajectory, Vec3(), Vec3(), abort_condition, processing_order);
            ros::Time e = ros::Time::now();

            if (ret)
            {
                int a = checkKinematicallyCorrect(trajectory);
                if (a == 0)
                    throw std::runtime_error("kinematically incorrect!");
            }

            if (ret)
            {
                m_trajectory_interface->write_to_file(trajectory);

                t_accm += (e.toSec() - n.toSec());
                num_succ++;
            }
            else
            {
                if (abort_condition == _abort_conditions_.OPTIMAL_OPTIMIZATION_FAILED)
                {
                    num_optimal_fail++;
                }

                num_fail++;
            }
        }
    }

    std::cout << "num_fail " << num_fail << '\n';
    std::cout << "num_optimal_fail " << num_optimal_fail << '\n';
    std::cout << "t per " << t_accm / num_succ << '\n';

    return 0;
}
