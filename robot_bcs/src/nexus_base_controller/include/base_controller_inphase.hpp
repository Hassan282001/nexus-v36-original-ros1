#ifndef BASE_CONTROLLER_INPHASE_H_
#define BASE_CONTROLLER_INPHASE_H_

#include <geometry_msgs/Twist.h>
#include <math.h>
#include <kinematic_base.hpp>
#include <mutex>
#include <nexus_base_controller/inPhaseCommand.h>

class BaseControllerInPhase
{

public:
    BaseControllerInPhase(ros::NodeHandle &nh, ros::NodeHandle &pnh, KinematicBase::kinematic_params);
    ~BaseControllerInPhase();

    void forwardKinematics(
        double &fr_v,
        double &fl_v,
        double &br_v,
        double &bl_v,
        double &fr_a,
        double &fl_a,
        double &br_a,
        double &bl_a,
        bool &,
        bool &) const;

    double m_D;
    double m_B;
    double m_L;
    double m_B_div_2;
    double m_D_minus_L;

    nexus_base_controller::inPhaseCommand m_cmd_inphase;

    std::mutex cmd_mutex;
    ros::Time m_cmd_time;
    const double pi_div_2 = M_PI / 2.0;

private:
    ros::NodeHandle m_nh, m_pnh;
    ros::Subscriber m_sub_in_phase;

    KinematicBase::kinematic_params p_kp;

    void cmdInPhaseCb(const geometry_msgs::Twist &msg);

    void turnOnTheSpot(double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a, const double &w) const;
    void inPhaseMode(double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a, bool &, bool &) const;
};

#endif