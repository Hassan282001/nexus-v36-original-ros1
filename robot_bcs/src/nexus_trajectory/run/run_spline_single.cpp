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
    int resolution = 8;
    std::vector<Vec3> control_points;
    std::vector<TRAJECTORY_PROCESSING_ORDER> processing_order = {TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                 TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                 TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY};

    std::vector<double> max_velocity = {5.0, 5.0, 5.0};
    std::vector<double> max_acceleration = {35.0, 35.0, 35.0};

    m_trajectory_interface->setParameterizeConfig(max_velocity, max_acceleration, resolution);
    m_trajectory_interface->setExhaustiveDebug(true);
    m_trajectory_interface->setTimeDebug(false);

    from = Vec3(0.0, 0.0, -0.7);
    double x = 0.1;
    double y = 0.1;
    double z = -0.7;

    m_trajectory_interface->checkWorkingArea(true);
    to = Vec3(x, y, z);

    nexus_trajectory::getRegularParabolic(control_points, from, to, 0.1);

    printControlPoints(control_points);

    m_trajectory_interface->setSplineConfig(control_points, resolution);

    file_name = "/home/jad/Desktop/trajectory/Sshape.txt";
    m_trajectory_interface->setDebugFileName(file_name);

    nexus_types::Trajectory trajectory;
    bool ret = m_trajectory_interface->get_trajectory(trajectory, Vec3(), Vec3(), abort_condition, processing_order);

    if (ret)
    {
        int a = checkKinematicallyCorrect(trajectory);
        if (a == 0)
            throw std::runtime_error("kinematically incorrect!");
    }

    if (ret)
    {
        m_trajectory_interface->write_to_file(trajectory);
    }

    return 0;
}
