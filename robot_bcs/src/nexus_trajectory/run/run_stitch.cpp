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

int main(int argc, char **argv)
{
    ros::init(argc, argv, "optimal_trajectory_run");

    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    std::shared_ptr<nexus_trajectory::TrajectoryInterface> m_trajectory_interface;
    m_trajectory_interface = std::make_shared<nexus_trajectory::TrajectoryInterface>("mid_delta_base_frame");

    m_trajectory_interface->setIncludeGripper(true);
    m_trajectory_interface->setGripperConfig(350);
    m_trajectory_interface->setGripperPositions(0, M_PI / 2);
    m_trajectory_interface->setGripperPaddingValue(0.75);

    std::unordered_map<uint8_t, std::shared_ptr<EnDat21_EncoderValue>> m_converters;

    m_converters[0] = std::make_shared<EnDat21_EncoderValue>(3140120, 35, true);
    m_converters[1] = std::make_shared<EnDat21_EncoderValue>(6221899, 31, true);
    m_converters[2] = std::make_shared<EnDat21_EncoderValue>(23389830, 31, false);
    m_converters[3] = std::make_shared<EnDat21_EncoderValue>(-2023, 10, true);

    m_trajectory_interface->setConverterMap(m_converters);

    Vec3 from;
    Vec3 to;
    uint8_t abort_condition;
    int resolution = 15;
    std::vector<Vec3> control_points;
    double vertical_offset;
    std::vector<TRAJECTORY_PROCESSING_ORDER> processing_order;
    processing_order = {
        TRAJECTORY_PROCESSING_ORDER::SPLINE,
        TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
        TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
        TRAJECTORY_PROCESSING_ORDER::IMPOSE_CONSTANT_TWIST};

    std::vector<double> max_velocity = {5.0, 5.0, 5.0};
    std::vector<double> max_acceleration = {25, 25, 25};

    m_trajectory_interface->setParameterizeConfig(max_velocity, max_acceleration, resolution);
    m_trajectory_interface->setExhaustiveDebug(true);
    m_trajectory_interface->setTimeDebug(true);

    m_trajectory_interface->checkWorkingArea(false);

    from = Vec3(0.0, 0.0, -0.6);
    to = Vec3(0.0, 0.0, -0.7);

    nexus_trajectory::getRegularSpline(control_points, from, to);
    printControlPoints(control_points);

    m_trajectory_interface->setSplineConfig(control_points, resolution);

    Eigen::VectorXd twist(6);
    twist << 0.0, 0.0, 0.0, 0.1, 0.0, 0.0;

    double projection_time = 1.0;
    int resolution_twist_projection = 9;

    m_trajectory_interface->preparteBaseDeltaTransformation();

    m_trajectory_interface->setTwistGripperConfig(twist, projection_time, resolution_twist_projection, 0.25);

    nexus_types::Trajectory trajectory;
    bool ret = m_trajectory_interface->get_trajectory(trajectory, from, to, abort_condition, processing_order);

    if (!ret)
    {
        std::cerr << "failed to get spline trajectory" << '\n';
        return 0;
    }

    int resolution_up = 5;
    m_trajectory_interface->setLineSpaceConfig(resolution_up);
    m_trajectory_interface->setParameterizeConfig(max_velocity, max_acceleration, resolution_up);

    processing_order = {TRAJECTORY_PROCESSING_ORDER::LINSPACE,
                        TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                        TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY};

    Vec3 final_pos(trajectory.getFinalPosition());
    final_pos += Vec3(0, 0, 0.1);

    nexus_types::Trajectory stitched_trajectory;
    ret = m_trajectory_interface->get_trajectory(stitched_trajectory, trajectory.getFinalPosition(), final_pos, abort_condition, processing_order);
    m_trajectory_interface->stitch_trajectories(trajectory, stitched_trajectory);

    std::cout << "AFTER STITCHING" << '\n';
    std::cout << trajectory << '\n';

    processing_order = {
        TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
        TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT};

    ret = m_trajectory_interface->get_trajectory(trajectory, Vec3(), Vec3(), abort_condition, processing_order);

    std::cout << "FINAL" << '\n';
    std::cout << trajectory << '\n';

    return 0;
}
