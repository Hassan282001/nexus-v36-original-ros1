#include "base_controller_real.hpp"
#include "random_utility.hpp"
using namespace nexus_utility;

TEST(SetCommand, test1)
{

    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
    bool b_linear, b_angular;
    bc.m_d_state = BaseControllerReal::DriveState::D_NONE;
    bc.m_prev_d_state = BaseControllerReal::DriveState::D_NONE;

    double offset_x = 1.32898775148;
    double offset_y = 1.14138470412;
    double radius = 0.4139057;

    bc.m_transition_speed_threshold = 0.01;

    double linear_x, linear_y, angular_z;
    bool linear, angular;

    for (int i = 0; i < 100; i++)
    {
        linear_x = fRand(-0.1, 0.1);
        linear_y = 0.0;
        angular_z = fRand(-0.1, 0.1);

        std::cout << "cmd " << linear_x << ' ' << angular_z << '\n';
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

        b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
        b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

        bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, linear, angular);
    }
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_set_command");
    return RUN_ALL_TESTS();
}
