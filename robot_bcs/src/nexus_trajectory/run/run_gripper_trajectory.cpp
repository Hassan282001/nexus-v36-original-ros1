#include "vec_types/vec.h"
#include "trajectory_interface.h"
#include <memory>
#include "enDat21_encoder.h"
#include <sys/stat.h>
#include <unistd.h>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "optimal_gripper_trajectory");

    ros::NodeHandle nh;

    std::shared_ptr<nexus_trajectory::TrajectoryInterface> m_trajectory_interface;
    m_trajectory_interface = std::make_shared<nexus_trajectory::TrajectoryInterface>("mid_delta_base_frame");
    m_trajectory_interface->preparteBaseDeltaTransformation();
    m_trajectory_interface->setIncludeGripper(true);

    std::unordered_map<uint8_t, std::shared_ptr<EnDat21_EncoderValue>> m_converters;

    m_converters[0] = std::make_shared<EnDat21_EncoderValue>(3140120, 35, true);
    m_converters[1] = std::make_shared<EnDat21_EncoderValue>(6221899, 31, true);
    m_converters[2] = std::make_shared<EnDat21_EncoderValue>(23389830, 31, false);
    m_converters[3] = std::make_shared<EnDat21_EncoderValue>(-2023, 10, true);

    m_trajectory_interface->setConverterMap(m_converters);

    std::vector<double> max_velocity = {5.0, 5.0, 5.0};
    std::vector<double> max_acceleration = {25.0, 25.0, 25.0};

    int resolution = 15;

    m_trajectory_interface->setLineSpaceConfig(resolution);
    m_trajectory_interface->setParameterizeConfig(max_velocity, max_acceleration, resolution);

    m_trajectory_interface->setGripperConfig(200.0);
    m_trajectory_interface->setGripperPositions(0.0, M_PI / 4);
    m_trajectory_interface->setGripperPaddingValue(0.2);

    std::vector<TRAJECTORY_PROCESSING_ORDER> processing_order = {TRAJECTORY_PROCESSING_ORDER::LINSPACE, TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS, TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY, TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT, TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT};
    m_trajectory_interface->setExhaustiveDebug(true);
    m_trajectory_interface->setTimeDebug(true);

    uint8_t abort_condition;
    nexus_types::Trajectory trajectory;
    m_trajectory_interface->get_trajectory(trajectory, Vec3(0, 0, -0.60), Vec3(0, 0, -0.7), abort_condition, processing_order);

    return 0;
}