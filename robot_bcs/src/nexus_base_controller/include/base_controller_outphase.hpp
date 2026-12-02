#ifndef BASE_CONTROLLER_OUTPHASE_H_
#define BASE_CONTROLLER_OUTPHASE_H_

#include <geometry_msgs/Twist.h>
#include <math.h>
#include <kinematic_base.hpp>
#include <mutex>

class BaseControllerOutPhase
{
public:
    FRIEND_TEST(ForwardInverseBaseTest, LinearX);
    FRIEND_TEST(ForwardInverseBaseTest, AngularZ);
    FRIEND_TEST(ForwardInverseBaseTest, LinearAngular);
    FRIEND_TEST(ForwardInverseBaseTest, m_transitionTest);
    FRIEND_TEST(ModifyCommands, m_transitionTest1);
    FRIEND_TEST(ModifyCommands, m_transitionTest2);
    FRIEND_TEST(ModifyCommands, m_transitionTest3);
    FRIEND_TEST(ModifyCommands, m_transitionTest4);
    FRIEND_TEST(ModifyCommands, m_transitionTest5);
    FRIEND_TEST(ModifyCommands, m_transitionTest6);
    FRIEND_TEST(TestJacobian, Test2);
    FRIEND_TEST(TestJacobian, Test3);
    FRIEND_TEST(TestJacobian, Test4);
    FRIEND_TEST(SetCommand, test1);

public:
    BaseControllerOutPhase(ros::NodeHandle &nh, ros::NodeHandle &pnh, KinematicBase::kinematic_params);
    ~BaseControllerOutPhase();

    void setMaxLinearAcceleration(const double &v) { m_max_linear_acceleration = v; }
    void setMaxAngularAcceleration(const double &v) { m_max_angular_acceleration = v; }
    void setMinCurvatureRadius(const double &v) { m_min_curvature_radius = v; }
    void setKinematicParams(const KinematicBase::kinematic_params &v) { p_kp = v; }
    void setCommand(const geometry_msgs::Twist &v) { m_cmd_outphase = v; }

    void limitAcceleration(const double &dt);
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

    geometry_msgs::Twist m_cmd_outphase;
    geometry_msgs::Twist m_last_cmd_outphase;

    std::mutex cmd_mutex;
    ros::Time m_cmd_time;
    const double pi_div_2 = M_PI / 2.0;

private:
    ros::NodeHandle m_nh, m_pnh;
    ros::Subscriber m_sub_out_phase;

    double m_max_linear_acceleration;
    double m_max_angular_acceleration;
    double m_min_curvature_radius;

    KinematicBase::kinematic_params p_kp;

    void cmdOutPhaseCb(const geometry_msgs::Twist &msg);
    void turnOnTheSpot(double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a, const double &w) const;
    void outPhaseMode(double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a, bool &, bool &) const;
};

#endif