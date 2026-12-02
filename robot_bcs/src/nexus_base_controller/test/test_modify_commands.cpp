#include <random>
#include <chrono>
#include "base_controller_real.hpp"

TEST(ModifyCommands, m_transitionTest1)
{

    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
    bool b_linear, b_angular;

    double linear_x, linear_y, angular_z;
    linear_x = 0.1;
    linear_y = 0.0;
    angular_z = 0.0;

    bc.m_d_state = BaseControllerReal::DriveState::D_NONE;
    bc.m_prev_d_state = BaseControllerReal::DriveState::D_NONE;

    double offset_x = 1.32898775148;
    double offset_y = 1.14138470412;
    double radius = 0.4139057;

    bc.m_transition_speed_threshold = 0.01;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
    bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

    b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
    b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

    bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
    bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

    ASSERT_EQ(bc.m_transition, BaseControllerReal::transitionState::T_NONE);
    ASSERT_EQ(bc.m_d_state, BaseControllerReal::DriveState::STRAIGHT);
    ASSERT_EQ(bc.m_prev_d_state, BaseControllerReal::DriveState::STRAIGHT);
}

TEST(ModifyCommands, m_transitionTest2)
{

    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
    bool b_linear, b_angular;

    double linear_x, linear_y, angular_z;
    linear_x = 0.1;
    linear_y = 0.0;
    angular_z = 0.0;

    bc.m_d_state = BaseControllerReal::DriveState::D_NONE;
    bc.m_prev_d_state = BaseControllerReal::DriveState::D_NONE;

    double offset_x = 1.32898775148;
    double offset_y = 1.14138470412;
    double radius = 0.4139057;

    bc.m_transition_speed_threshold = 0.01;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
    bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

    b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
    b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

    bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
    bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

    bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
    bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

    b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
    b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

    bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
    bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

    ASSERT_EQ(bc.m_transition, BaseControllerReal::transitionState::T_NONE);
    ASSERT_EQ(bc.m_d_state, BaseControllerReal::DriveState::STRAIGHT);
    ASSERT_EQ(bc.m_prev_d_state, BaseControllerReal::DriveState::STRAIGHT);
}

TEST(ModifyCommands, m_transitionTest3)
{

    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
    bool b_linear, b_angular;

    double linear_x, linear_y, angular_z;
    linear_x = 0.1;
    linear_y = 0.0;
    angular_z = 0.0;

    bc.m_d_state = BaseControllerReal::DriveState::D_NONE;
    bc.m_prev_d_state = BaseControllerReal::DriveState::D_NONE;

    double offset_x = 1.32898775148;
    double offset_y = 1.14138470412;
    double radius = 0.4139057;

    bc.m_transition_speed_threshold = 0.01;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
    bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

    b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
    b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);
    bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
    bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

    bc.p_current_fr_wheel = fr_v;
    bc.p_current_fl_wheel = fl_v;
    bc.p_current_bl_wheel = bl_v;
    bc.p_current_br_wheel = br_v;

    bc.p_current_fr = fr_a;
    bc.p_current_fl = fl_a;
    bc.p_current_bl = bl_a;
    bc.p_current_br = br_a;

    for (size_t i = 0; i < 10; i++)
    {
        linear_x = 0.0;
        linear_y = 0.0;
        angular_z = 0.1;

        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

        b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
        b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

        bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
        bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);
    }

    ASSERT_EQ(bc.m_transition, BaseControllerReal::transitionState::DRIVE_TO_STATIONARY);
    ASSERT_EQ(bc.m_d_state, BaseControllerReal::DriveState::ONSPOTTURN);
    ASSERT_EQ(bc.m_prev_d_state, BaseControllerReal::DriveState::STRAIGHT);

    ASSERT_EQ(fr_v, 0);
    ASSERT_EQ(fl_v, 0);
    ASSERT_EQ(br_v, 0);
    ASSERT_EQ(bl_v, 0);
}

TEST(ModifyCommands, m_transitionTest4)
{

    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
    bool b_linear, b_angular;
    double linear_x, linear_y, angular_z;
    linear_x = 0.1;
    linear_y = 0.0;
    angular_z = 0.0;

    bc.m_d_state = BaseControllerReal::DriveState::D_NONE;
    bc.m_prev_d_state = BaseControllerReal::DriveState::D_NONE;

    double offset_x = 1.32898775148;
    double offset_y = 1.14138470412;
    double radius = 0.4139057;

    bc.m_transition_speed_threshold = 0.01;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
    bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

    b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
    b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

    bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
    bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

    bc.p_current_fr_wheel = fr_v;
    bc.p_current_fl_wheel = fl_v;
    bc.p_current_bl_wheel = bl_v;
    bc.p_current_br_wheel = br_v;

    bc.p_current_fr = fr_a;
    bc.p_current_fl = fl_a;
    bc.p_current_bl = bl_a;
    bc.p_current_br = br_a;

    for (size_t i = 0; i < 10; i++)
    {
        linear_x = 0.0;
        linear_y = 0.0;
        angular_z = 0.1;

        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

        b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
        b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

        bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
        bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

        if (i == 2)
        {

            bc.p_current_fr_wheel = fr_v;
            bc.p_current_fl_wheel = fl_v;
            bc.p_current_bl_wheel = bl_v;
            bc.p_current_br_wheel = br_v;
        }
    }

    ASSERT_EQ(bc.m_transition, BaseControllerReal::transitionState::STATIONARY_TO_ONSPOTPOSITION);
    ASSERT_EQ(bc.m_d_state, BaseControllerReal::DriveState::ONSPOTTURN);
    ASSERT_EQ(bc.m_prev_d_state, BaseControllerReal::DriveState::STRAIGHT);

    ASSERT_EQ(fr_v, 0);
    ASSERT_EQ(fl_v, 0);
    ASSERT_EQ(br_v, 0);
    ASSERT_EQ(bl_v, 0);
}

TEST(ModifyCommands, m_transitionTest5)
{
    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
    bool b_linear, b_angular;

    double linear_x, linear_y, angular_z;
    linear_x = 0.1;
    linear_y = 0.0;
    angular_z = 0.0;

    bc.m_d_state = BaseControllerReal::DriveState::D_NONE;
    bc.m_prev_d_state = BaseControllerReal::DriveState::D_NONE;

    double offset_x = 1.32898775148;
    double offset_y = 1.14138470412;
    double radius = 0.4139057;

    bc.m_transition_speed_threshold = 0.01;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
    bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

    b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
    b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

    bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
    bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

    bc.p_current_fr_wheel = fr_v;
    bc.p_current_fl_wheel = fl_v;
    bc.p_current_bl_wheel = bl_v;
    bc.p_current_br_wheel = br_v;

    bc.p_current_fr = fr_a;
    bc.p_current_fl = fl_a;
    bc.p_current_bl = bl_a;
    bc.p_current_br = br_a;

    for (size_t i = 0; i < 10; i++)
    {
        linear_x = 0.0;
        linear_y = 0.0;
        angular_z = 0.1;

        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

        b_linear = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.x) > 1e-5) || (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.linear.y) > 1e-5);
        b_angular = (fabs(bc.m_out_phase_kinematics->m_cmd_outphase.angular.z) > 1e-5);

        bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);
        bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

        if (i == 2)
        {

            bc.p_current_fr_wheel = fr_v;
            bc.p_current_fl_wheel = fl_v;
            bc.p_current_bl_wheel = bl_v;
            bc.p_current_br_wheel = br_v;
        }

        if (i == 4)
        {
            bc.p_current_fr = fr_a;
            bc.p_current_fl = fl_a;
            bc.p_current_bl = bl_a;
            bc.p_current_br = br_a;
        }
    }

    ASSERT_EQ(bc.m_transition, BaseControllerReal::transitionState::T_NONE);
    ASSERT_EQ(bc.m_d_state, BaseControllerReal::DriveState::ONSPOTTURN);
    ASSERT_EQ(bc.m_prev_d_state, BaseControllerReal::DriveState::ONSPOTTURN);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "modify_cmmands");
    return RUN_ALL_TESTS();
}
