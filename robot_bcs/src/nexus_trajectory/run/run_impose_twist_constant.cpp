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
    m_trajectory_interface->setGripperConfig(500);
    m_trajectory_interface->setGripperPositions(0, M_PI / 2);
    m_trajectory_interface->setGripperPaddingValue(0.75);

    Vec3 from;
    Vec3 to;
    uint8_t abort_condition;
    int resolution = 10;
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

    Eigen::VectorXd twist(6);
    twist << 0.0, 0.0, 0.0, 0.1, 0.0, 0.0;

    double projection_time = 1.0;
    double acc_time = 0.5;
    int resolution_twist_projection = 5;
    m_trajectory_interface->preparteBaseDeltaTransformation();

    m_trajectory_interface->setTwistGripperConfig(twist, projection_time, resolution_twist_projection, 0.25);

    m_trajectory_interface->setSplineConfig(control_points, resolution);

    nexus_types::Trajectory trajectory;
    bool ret = m_trajectory_interface->get_trajectory(trajectory, from, to, abort_condition, processing_order);

    if (!ret)
    {
        std::cerr << "failed to get spline trajectory" << '\n';
        return 0;
    }

    return 0;
}
