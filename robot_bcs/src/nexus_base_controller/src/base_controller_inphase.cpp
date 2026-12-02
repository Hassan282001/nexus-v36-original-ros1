#include <chrono>
#include <thread>
#include "base_controller_inphase.hpp"

BaseControllerInPhase::~BaseControllerInPhase()
{
}

BaseControllerInPhase::BaseControllerInPhase(ros::NodeHandle &nh, ros::NodeHandle &pnh, KinematicBase::kinematic_params params) : m_nh(nh), m_pnh(pnh)
{
    p_kp = params;

    double multiplier = m_pnh.param("inphase_multiplier", 3.0);
    m_D = p_kp.offset_x * multiplier;
    m_B = p_kp.offset_y * 2;
    m_L = p_kp.offset_x * 2;
    m_B_div_2 = m_B / 2;

    if (m_L > m_D)
    {
        ROS_ERROR("L is greater than D, capping. This will result in car like steering");
        m_D = m_L;
    }

    m_D_minus_L = m_D - m_L;
    m_sub_in_phase = m_nh.subscribe("cmd_vel", 1, &BaseControllerInPhase::cmdInPhaseCb, this);
}

void BaseControllerInPhase::turnOnTheSpot(double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a, const double &w) const
{

    double ox_m_w = p_kp.offset_x * w;
    double oy_m_w = p_kp.offset_y * w;

    double d = ox_m_w / oy_m_w;

    fl_a = atan(-d);
    bl_a = -fl_a;
    br_a = fl_a;
    fr_a = bl_a;

    double c_fl_a = cos(fl_a);

    fl_v = -oy_m_w / c_fl_a;
    bl_v = fl_v;
    br_v = -fl_v;
    fr_v = br_v;
}

void BaseControllerInPhase::inPhaseMode(double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a, bool &b_linear, bool &b_angular) const
{

    b_angular = (fabs(m_cmd_inphase.steering_angle) > 1e-5 || fabs(m_cmd_inphase.spin_speed) > 1e-5);
    b_linear = (fabs(m_cmd_inphase.speed_x) > 1e-5);

    if (b_angular && !b_linear)
    {
        turnOnTheSpot(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, m_cmd_inphase.spin_speed);
    }
    else if (b_angular && b_linear)
    {

        if (m_cmd_inphase.speed_x > 0) // going forward
        {
            if (m_cmd_inphase.steering_angle < 0)
            {

                fr_a = m_cmd_inphase.steering_angle;
                double R = (m_D / tan(fabs(m_cmd_inphase.steering_angle))) + m_B_div_2;
                fl_a = -1 * atan(m_D / (R + m_B_div_2));
                bl_a = -1 * atan(m_D_minus_L / (R + m_B_div_2));
                br_a = -1 * atan(m_D_minus_L / (R - m_B_div_2));
            }
            else
            {

                fl_a = m_cmd_inphase.steering_angle;
                double R = (m_D / tan(fabs(m_cmd_inphase.steering_angle))) + m_B_div_2;
                fr_a = atan(m_D / (R + m_B_div_2));
                bl_a = atan(m_D_minus_L / (R - m_B_div_2));
                br_a = atan(m_D_minus_L / (R + m_B_div_2));
            }
        }
        else // going backwards
        {
            if (m_cmd_inphase.steering_angle < 0)
            {

                bl_a = m_cmd_inphase.steering_angle;
                double R = (m_D / tan(fabs(m_cmd_inphase.steering_angle))) + m_B_div_2;
                br_a = -1 * atan(m_D / (R + m_B_div_2));
                fr_a = -1 * atan(m_D_minus_L / (R + m_B_div_2));
                fl_a = -1 * atan(m_D_minus_L / (R - m_B_div_2));
            }
            else
            {

                br_a = m_cmd_inphase.steering_angle;
                double R = (m_D / tan(fabs(m_cmd_inphase.steering_angle))) + m_B_div_2;
                bl_a = atan(m_D / (R + m_B_div_2));
                fr_a = atan(m_D_minus_L / (R - m_B_div_2));
                fl_a = atan(m_D_minus_L / (R + m_B_div_2));
            }
        }

        fl_v = (m_cmd_inphase.speed_x) / cos(fl_a);
        bl_v = (m_cmd_inphase.speed_x) / cos(bl_a);
        br_v = (m_cmd_inphase.speed_x) / cos(br_a);
        fr_v = (m_cmd_inphase.speed_x) / cos(fr_a);
    }
    else if (b_linear && !b_angular)
    {
        fl_v = m_cmd_inphase.speed_x;
        bl_v = m_cmd_inphase.speed_x;
        br_v = m_cmd_inphase.speed_x;
        fr_v = m_cmd_inphase.speed_x;
    }
}

void BaseControllerInPhase::forwardKinematics(
    double &fr_v,
    double &fl_v,
    double &br_v,
    double &bl_v,
    double &fr_a,
    double &fl_a,
    double &br_a,
    double &bl_a,
    bool &b_linear,
    bool &b_angular) const
{

    fr_v = 0.0;
    fl_v = 0.0;
    br_v = 0.0;
    bl_v = 0.0;
    fr_a = 0.0;
    fl_a = 0.0;
    br_a = 0.0;
    bl_a = 0.0;

    inPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);

    fr_v = fabs(fr_a) > pi_div_2 ? -fr_v : fr_v;
    fr_a = fr_a > pi_div_2 ? fr_a - M_PI : fr_a;
    fr_a = fr_a < -pi_div_2 ? fr_a + M_PI : fr_a;
    fl_v = fabs(fl_a) > pi_div_2 ? -fl_v : fl_v;
    fl_a = fl_a > pi_div_2 ? fl_a - M_PI : fl_a;
    fl_a = fl_a < -pi_div_2 ? fl_a + M_PI : fl_a;
    br_v = fabs(br_a) > pi_div_2 ? -br_v : br_v;
    br_a = br_a > pi_div_2 ? br_a - M_PI : br_a;
    br_a = br_a < -pi_div_2 ? br_a + M_PI : br_a;
    bl_v = fabs(bl_a) > pi_div_2 ? -bl_v : bl_v;
    bl_a = bl_a > pi_div_2 ? bl_a - M_PI : bl_a;
    bl_a = bl_a < -pi_div_2 ? bl_a + M_PI : bl_a;
}

nexus_base_controller::inPhaseCommand convertTwistToInPhase(const geometry_msgs::Twist &msg)
{

    nexus_base_controller::inPhaseCommand inphasecmd;
    bool linear = fabs(msg.linear.x) > 1e-5;
    bool angular = fabs(msg.angular.z) > 1e-5;

    inphasecmd.steering_angle = 0;
    inphasecmd.speed_x = 0;
    inphasecmd.spin_speed = 0;

    if (angular && !linear)
    {
        inphasecmd.spin_speed = msg.angular.z;
    }
    else if (angular && linear)
    {
        inphasecmd.steering_angle = msg.angular.z;
        inphasecmd.speed_x = msg.linear.x;
    }
    else if (linear && !angular)
    {
        inphasecmd.speed_x = msg.linear.x;
    }

    return inphasecmd;
}

void BaseControllerInPhase::cmdInPhaseCb(const geometry_msgs::Twist &msg)
{
    std::lock_guard<std::mutex> scoped_lock(cmd_mutex);
    m_cmd_inphase = convertTwistToInPhase(msg);

    bool angular = (fabs(m_cmd_inphase.steering_angle) > 1e-5 || fabs(m_cmd_inphase.spin_speed) > 1e-5);
    bool linear = (fabs(m_cmd_inphase.speed_x) > 1e-5);

    if (angular && linear)
    {
        if (m_cmd_inphase.steering_angle < -0.33)
            m_cmd_inphase.steering_angle = -0.33;
        if (m_cmd_inphase.steering_angle > 0.33)
            m_cmd_inphase.steering_angle = 0.33;
    }

    m_cmd_time = ros::Time::now();
}
