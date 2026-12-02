#ifndef BASE_CONTROLLER_REAL_H_
#define BASE_CONTROLLER_REAL_H_

#include <ros/ros.h>
#include <nexus_action_service_definition/linakP.h>
#include <sensor_msgs/JointState.h>
#include "base_controller_outphase.hpp"
#include "base_controller_inphase.hpp"
#include "kinematic_base.hpp"
#include "derivative.h"

class BaseControllerReal : public KinematicBase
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
    ros::NodeHandle m_nh, m_pnh;
    BaseControllerReal(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~BaseControllerReal();
    enum DriveState
    {
        STRAIGHT,
        ONSPOT
    };

    enum TransitionState
    {
        T_NONE,
        STOP_ONSPOT_ROTATION,
        UNSET_ONSPOT_POSITION,
        STOP_STRAIGHT,
        SET_ONSPOT_POSITION
    };

    enum ControlMode
    {
        OUTPHASE,
        INPHASE
    };

    void initializeThread();

private:
    std::thread m_control_thread;
    std::atomic_bool m_control_thread_boolean;

    std::optional<double> m_transition_timer;
    
    DriveState m_drive_state, m_prev_d_state;
    TransitionState m_transition;

    ControlMode m_default_control_mode;
    ControlMode m_control_mode;
    double m_last_outphase_request;


    std::shared_ptr<BaseControllerOutPhase> m_out_phase_kinematics;
    std::shared_ptr<BaseControllerInPhase> m_in_phase_kinematics;

    ros::Publisher m_wheel_transition_completed;

    double m_transition_speed_threshold;
    bool m_modify_commands;
    double m_derivative_threshold;

    ros::Subscriber m_outphase_sub;
    void outphase_cb(const std_msgs::Bool &msg);
    void cleanUp();
    void control(double sec_idle);
    void modifyCommands(const bool b_linear, const bool b_angular, double& fr_v, double& fl_v, double& br_v, double& bl_v, double& fr_a, double& fl_a, double& br_a, double& bl_a);
    void stateCb(const sensor_msgs::JointState &msg);
    void publishCommands(const double &fr_v, const double &fl_v, const double &br_v, const double &bl_v, const double &fr_a, const double &fl_a, const double &br_a, const double &bl_a);
    bool validate_transition_timer(TransitionState transition_state, DriveState drive_state);
};

#endif