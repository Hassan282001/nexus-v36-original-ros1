#include "base_controller_real.hpp"
#include "random_utility.hpp"
using namespace nexus_utility;

TEST(ForwardInverseBaseTest, LinearX)
{
    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    for (size_t i = 0; i < 100; i++)
    {
        double linear_x = fRand(-0.2, 0.2);
        double linear_y = 0;
        double offset_x = fRand(0.2, 0.5);
        double offset_y = fRand(0.2, 0.5);
        double radius = fRand(0.2, 0.5);

        bc.p_kp.offset_x = offset_x;
        bc.p_kp.offset_y = offset_y;
        bc.p_kp.K = 4 * pow(bc.p_kp.offset_x, 2) + 4 * pow(bc.p_kp.offset_y, 2);

        bc.p_kp.radius = radius;

        bc.m_out_phase_kinematics->p_kp = bc.p_kp;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        float K = 4 * pow(offset_x, 2) + 4 * pow(offset_y, 2);

        double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
        bool linear, angular;

        bc.m_out_phase_kinematics->forwardKinematics(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, linear, angular);
        fr_v = fr_v / radius;
        fl_v = fl_v / radius;
        br_v = br_v / radius;
        bl_v = bl_v / radius;

        double bodyvx, bodyvy;
        double w;
        bc.getVelocity(fr_a, fl_a, bl_a, br_a, fr_v, fl_v, bl_v, br_v, bodyvx, bodyvy, w);

        ASSERT_NEAR(linear_x, bodyvx, 1e-3);
        ASSERT_NEAR(linear_y, bodyvy, 1e-3);
    }
}

TEST(ForwardInverseBaseTest, AngularZ)
{

    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    for (size_t i = 0; i < 100; i++)
    {
        double linear_x = 0;
        double linear_y = 0;
        double angular_z = fRand(-0.2, 0.2);
        double offset_x = fRand(0.2, 0.5);
        double offset_y = fRand(0.2, 0.5);
        double radius = fRand(0.2, 0.5);

        bc.p_kp.offset_x = offset_x;
        bc.p_kp.offset_y = offset_y;
        bc.p_kp.K = 4 * pow(bc.p_kp.offset_x, 2) + 4 * pow(bc.p_kp.offset_y, 2);

        bc.p_kp.radius = radius;
        bc.m_out_phase_kinematics->p_kp = bc.p_kp;
        bc.m_out_phase_kinematics->m_min_curvature_radius = 5.5;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

        float K = 4 * pow(offset_x, 2) + 4 * pow(offset_y, 2);
        double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
        bool linear, angular;
        bc.m_out_phase_kinematics->forwardKinematics(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, linear, angular);

        fr_v = fr_v / radius;
        fl_v = fl_v / radius;
        br_v = br_v / radius;
        bl_v = bl_v / radius;

        double bodyvx, bodyvy;
        double w;
        bc.getVelocity(fr_a, fl_a, bl_a, br_a, fr_v, fl_v, bl_v, br_v, bodyvx, bodyvy, w);

        ASSERT_NEAR(linear_x, bodyvx, 1e-3);
        ASSERT_NEAR(linear_y, bodyvy, 1e-3);
        ASSERT_NEAR(angular_z, w, 1e-3);
    }
}

TEST(ForwardInverseBaseTest, LinearAngular)
{

    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    for (size_t i = 0; i < 100; i++)
    {
        double linear_x = fRand(-0.2, 0.2);
        double linear_y = 0;
        double angular_z = fRand(-0.2, 0.2);
        double offset_x = fRand(0.2, 0.5);
        double offset_y = fRand(0.2, 0.5);
        double radius = fRand(0.2, 0.5);

        bc.p_kp.offset_x = offset_x;
        bc.p_kp.offset_y = offset_y;
        bc.p_kp.K = 4 * pow(bc.p_kp.offset_x, 2) + 4 * pow(bc.p_kp.offset_y, 2);

        bc.p_kp.radius = radius;

        bc.m_out_phase_kinematics->m_min_curvature_radius = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

        double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;

        bc.m_out_phase_kinematics->p_kp = bc.p_kp;
        bool linear, angular;
        bc.m_out_phase_kinematics->forwardKinematics(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, linear, angular);

        fr_v = fr_v / radius;
        fl_v = fl_v / radius;
        br_v = br_v / radius;
        bl_v = bl_v / radius;

        double bodyvx, bodyvy;
        double w;
        bc.getVelocity(fr_a, fl_a, bl_a, br_a, fr_v, fl_v, bl_v, br_v, bodyvx, bodyvy, w);

        ASSERT_NEAR(linear_x, bodyvx, 1e-3);
        ASSERT_NEAR(linear_y, bodyvy, 1e-3);
        ASSERT_NEAR(angular_z, w, 1e-3);
    }
}

TEST(ForwardInverseBaseTest, m_transitionTest)
{

    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    bc.m_d_state = BaseControllerReal::DriveState::D_NONE;
    bc.m_prev_d_state = BaseControllerReal::DriveState::D_NONE;

    bool b_linear = true;
    bool b_angular = false;
    double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
    bc.modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "forward_inverse_test");
    return RUN_ALL_TESTS();
}
