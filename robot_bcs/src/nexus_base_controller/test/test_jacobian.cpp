#include "base_controller_real.hpp"
#include "random_utility.hpp"
using namespace nexus_utility;

TEST(TestJacobian, Test2)
{
    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    bc.m_velocity_covariance_multiplier = 1.0;
    bc.m_steering_covariance = 0.01;
    bc.m_vel_covariance_minimum = 0.1;

    double dt = 0.1;
    double fr_a;
    double fl_a;
    double bl_a;
    double br_a;
    double fr_v;
    double fl_v;
    double bl_v;
    double br_v;

    double linear_x;
    double linear_y;
    double angular_z;

    linear_x = 0;
    linear_y = 0;
    angular_z = 0;

    bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
    bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
    bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;

    bool linear, angular;
    bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, linear, angular);

    bc.retreiveVelocityCovariance(
        fr_a,
        fl_a,
        bl_a,
        br_a,
        fr_v,
        fl_v,
        bl_v,
        br_v);

    Eigen::LLT<Eigen::MatrixXd> lltOfC(bc.m_vel_covariance); // compute the Cholesky decomposition of C
    ASSERT_NE(lltOfC.info(), Eigen::NumericalIssue);
}

TEST(TestJacobian, Test3)
{
    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    bc.m_velocity_covariance_multiplier = 1.0;
    bc.m_steering_covariance = 0.01;
    bc.m_vel_covariance_minimum = 0.1;

    double dt = 0.1;
    double fr_a;
    double fl_a;
    double bl_a;
    double br_a;
    double fr_v;
    double fl_v;
    double bl_v;
    double br_v;

    double linear_x;
    double linear_y;
    double angular_z;
    bool linear, angular;

    for (int i = 0; i < 10; i++)
    {
        linear_x = fRand(-1.0, 1.0);
        linear_y = 0;
        angular_z = fRand(-1.0, 1.0);

        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;
        bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, linear, angular);

        fr_v = 0.0;
        fl_v = 0.0;
        bl_v = 0.0;
        br_v = 0.0;

        bc.retreiveVelocityCovariance(
            fr_a,
            fl_a,
            bl_a,
            br_a,
            fr_v,
            fl_v,
            bl_v,
            br_v);

        Eigen::LLT<Eigen::MatrixXd> lltOfC(bc.m_vel_covariance); // compute the Cholesky decomposition of C
        ASSERT_NE(lltOfC.info(), Eigen::NumericalIssue);
    }
}

TEST(TestJacobian, Test4)
{
    ros::NodeHandle nh, pnh("~");
    BaseControllerReal bc = BaseControllerReal(nh, pnh);

    bc.m_velocity_covariance_multiplier = 1.0;
    bc.m_steering_covariance = 0.01;
    bc.m_vel_covariance_minimum = 0.1;

    double dt = 0.1;
    double fr_a;
    double fl_a;
    double bl_a;
    double br_a;
    double fr_v;
    double fl_v;
    double bl_v;
    double br_v;

    double linear_x;
    double linear_y;
    double angular_z;
    bool linear, angular;
    for (int i = 0; i < 10; i++)
    {
        linear_x = fRand(-1.0, 1.0);
        linear_y = 0;
        angular_z = fRand(-1.0, 1.0);

        bc.m_out_phase_kinematics->m_cmd_outphase.linear.x = linear_x;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.y = linear_y;
        bc.m_out_phase_kinematics->m_cmd_outphase.linear.z = 0.0;
        bc.m_out_phase_kinematics->m_cmd_outphase.angular.z = angular_z;
        bc.m_out_phase_kinematics->outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, linear, angular);

        bc.retreiveVelocityCovariance(
            fr_a,
            fl_a,
            bl_a,
            br_a,
            fr_v,
            fl_v,
            bl_v,
            br_v);

        Eigen::LLT<Eigen::MatrixXd> lltOfC(bc.m_vel_covariance); // compute the Cholesky decomposition of C
        ASSERT_NE(lltOfC.info(), Eigen::NumericalIssue);
    }
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "test_jacobian");
    return RUN_ALL_TESTS();
}
