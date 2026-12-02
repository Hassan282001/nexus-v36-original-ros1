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
    std::vector<TRAJECTORY_PROCESSING_ORDER> processing_order = {
        TRAJECTORY_PROCESSING_ORDER::LINSPACE,
        TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
        TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
        TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
        TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT};

    std::vector<double> max_velocity = {5.0, 5.0, 5.0};
    std::vector<double> max_acceleration = {8.0, 8.0, 8.0};

    m_trajectory_interface->setParameterizeConfig(max_velocity, max_acceleration, resolution);
    m_trajectory_interface->setExhaustiveDebug(true);
    m_trajectory_interface->setTimeDebug(true);

    m_trajectory_interface->checkWorkingArea(false);

    from = Vec3(0.0, 0.0, -0.6);
    to = Vec3(0.1, 0.0, -0.7);
    m_trajectory_interface->setSplineConfig(control_points, resolution);
    m_trajectory_interface->setLineSpaceConfig(resolution);

    nexus_types::Trajectory trajectory;
    m_trajectory_interface->get_trajectory(trajectory, from, to, abort_condition, processing_order);

    return 0;
}
