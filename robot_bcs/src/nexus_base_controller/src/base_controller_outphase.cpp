#include <chrono>
#include <thread>
#include "base_controller_outphase.hpp"

BaseControllerOutPhase::~BaseControllerOutPhase()
{
}

BaseControllerOutPhase::BaseControllerOutPhase(ros::NodeHandle &nh, ros::NodeHandle &pnh, KinematicBase::kinematic_params params) : m_nh(nh), m_pnh(pnh)
{
    p_kp = params;
    m_min_curvature_radius = m_pnh.param("min_curvature_radius", 5.5);

    m_max_linear_acceleration = m_pnh.param("max_linear_acceleration", 1.0);
    if (m_max_linear_acceleration < 0)
    {
        ROS_WARN("Max linear acceleration given is negative! reversing.");
        m_max_linear_acceleration *= -1;
    }

    m_max_angular_acceleration = m_pnh.param("max_angular_acceleration", 1.0);
    if (m_max_angular_acceleration < 0)
    {
        ROS_WARN("Max angular acceleration given is negative! reversing.");
        m_max_angular_acceleration *= -1;
    }

    m_sub_out_phase = m_nh.subscribe("cmd_vel", 1, &BaseControllerOutPhase::cmdOutPhaseCb, this);
}

void BaseControllerOutPhase::limitAcceleration(const double &dt)
{

    if (dt <= 0)
    {
        ROS_ERROR("dt received is less than or equal to zero, not limiting.");
        return;
    }

    double linear_acceleration = (m_cmd_outphase.linear.x - m_last_cmd_outphase.linear.x) / dt;

    if (linear_acceleration > m_max_linear_acceleration)
    {
        m_cmd_outphase.linear.x = m_last_cmd_outphase.linear.x + m_max_linear_acceleration * dt;
    }
    else if (linear_acceleration < -m_max_linear_acceleration)
    {
        m_cmd_outphase.linear.x = m_last_cmd_outphase.linear.x - m_max_linear_acceleration * dt;
    }

    double angular_acceleration = (m_cmd_outphase.angular.z - m_last_cmd_outphase.angular.z) / dt;

    ROS_DEBUG_STREAM("dt " << dt);
    ROS_DEBUG_STREAM("last_cmd: linear.x: " << m_last_cmd_outphase.linear.x);
    ROS_DEBUG_STREAM("last_cmd: angular.z: " << m_last_cmd_outphase.angular.z);
    ROS_DEBUG_STREAM("current_cmd: linear.x: " << m_cmd_outphase.linear.x);
    ROS_DEBUG_STREAM("current_cmd: angular.z: " << m_cmd_outphase.angular.x);

    if (angular_acceleration > m_max_angular_acceleration)
    {
        m_cmd_outphase.angular.z = m_last_cmd_outphase.angular.z + m_max_angular_acceleration * dt;
    }
    else if (angular_acceleration < -m_max_angular_acceleration)
    {
        m_cmd_outphase.angular.z = m_last_cmd_outphase.angular.z - m_max_angular_acceleration * dt;
    }
}

void BaseControllerOutPhase::turnOnTheSpot(double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a, const double &w) const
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

void BaseControllerOutPhase::outPhaseMode(double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a, bool &b_linear, bool &b_angular) const
{

    const double vx = m_cmd_outphase.linear.x;
    const double vy = m_cmd_outphase.linear.y;
    double w = m_cmd_outphase.angular.z;

    const double f_vx = fabs(vx);
    const double f_vy = fabs(vy);
    double f_w = fabs(w);

    b_linear = (f_vx > 1e-5);
    b_angular = (f_w > 1e-5);
    bool b_strafe = (f_vy > 1e-5);

    if (b_strafe)
    {
        ROS_ERROR("Sidways motion not supported on V3 Robots");
        return;
    }
    else if (b_angular && !b_linear)
    {
        turnOnTheSpot(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, w);
    }
    else if (!b_linear && !b_angular)
    {
        return;
    }
    else
    {

        if (b_linear && b_angular)
        {

            double curve_radius = f_vx / f_w;
            while (curve_radius < m_min_curvature_radius)
            {
                w = w * 0.9;
                f_w = fabs(w);
                curve_radius = f_vx / f_w;
            }
        }

        double ox_m_w = p_kp.offset_x * w;
        double oy_m_w = p_kp.offset_y * w;
        double vy_p_ox_mul_w = vy + ox_m_w;
        double vy_m_ox_mul_w = vy - ox_m_w;
        double vx_m_oy_mul_w = vx - oy_m_w;
        double vx_p_oy_mul_w = vx + oy_m_w;

        fl_a = atan(vy_p_ox_mul_w / vx_m_oy_mul_w);
        bl_a = -fl_a;

        br_a = atan(vy_m_ox_mul_w / vx_p_oy_mul_w);
        fr_a = -br_a;

        fl_v = vx_m_oy_mul_w / cos(fl_a);
        bl_v = fl_v;
        br_v = vx_p_oy_mul_w / cos(br_a);
        fr_v = br_v;
    }
}

void BaseControllerOutPhase::forwardKinematics(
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

    outPhaseMode(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a, b_linear, b_angular);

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

void BaseControllerOutPhase::cmdOutPhaseCb(const geometry_msgs::Twist &msg)
{
    std::lock_guard<std::mutex> scoped_lock(cmd_mutex);
    m_cmd_outphase = msg;
    m_cmd_time = ros::Time::now();
}
