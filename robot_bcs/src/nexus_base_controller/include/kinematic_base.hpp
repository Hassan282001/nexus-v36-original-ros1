#ifndef KINEMATIC_BASE_H_
#define KINEMATIC_BASE_H_

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <eigen3/Eigen/Dense>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <eigen3/Eigen/Dense>
#include <thread>
#include <std_msgs/Float64.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>
#include <random>
#include "make_psd.h"
#include "nexus_base_controller/toggleBroadcast.h"
#include "odometry_jacobian.h"

void normalize_angle(double &phi);

class KinematicBase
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
    KinematicBase(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~KinematicBase();

    void publishOdom(const ros::Time &now);

    struct kinematic_params
    {
        double radius;
        double da_fl;
        double da_bl;
        double da_br;
        double da_fr;
        double K;
        double offset_x, offset_y;
        double c1, c2, c3, c4, c5, c6, c7, c8, c9;
    };

    ros::Publisher p_pub_bl_w, p_pub_br_w, p_pub_fl_w, p_pub_fr_w, p_pub_bl_r, p_pub_br_r, p_pub_fl_r, p_pub_fr_r;
    ros::Subscriber p_sub_state;
    bool p_first_iteration;
    ros::Time p_last_time_control;
    bool p_limit_acceleration;
    bool p_steering_only;
    kinematic_params p_kp;
    bool p_first;

    double p_current_fr_wheel, p_current_fl_wheel, p_current_br_wheel, p_current_bl_wheel;
    double p_current_fr, p_current_fl, p_current_br, p_current_bl;

    uint8_t p_index_fr_rot, p_index_fl_rot, p_index_br_rot, p_index_bl_rot;
    uint8_t p_index_fr_whe, p_index_fl_whe, p_index_br_whe, p_index_bl_whe;

    ros::Time p_last_time_feedback;

    double p_last_fr, p_last_fl, p_last_br, p_last_bl;
    double p_last_fr_wheel, p_last_fl_wheel, p_last_br_wheel, p_last_bl_wheel;

    bool p_debug;

    double p_prev_fr_a, p_prev_fl_a, p_prev_br_a, p_prev_bl_a;
    const double pi_div_2 = M_PI / 2.0;

    bool f_fr_v_ = false;
    bool f_fl_v_ = false;
    bool f_bl_v_ = false;
    bool f_br_v_ = false;
    
    bool f_fr_r_ = false;
    bool f_fl_r_ = false;
    bool f_bl_r_ = false;
    bool f_br_r_ = false;
    
private:
    void resetOdomCb(const std_msgs::Bool &msg);
    void setupDdreconfigureParams();
    void varianceCb(double value);
    void steeringVarianceCb(double value);
    void radiusMultiplierCb(double value);
    void getVelocity(const double &fr, const double &fl, const double &bl, const double &br, const double &fr_v, const double &fl_v, const double &bl_v, const double &br_v, double &bodyvx, double &bodyvy, double &w) const;
    void addNoise(double &v, const double &covariance);
    bool toggleBroadcastCB(nexus_base_controller::toggleBroadcast::Request &rqt, nexus_base_controller::toggleBroadcast::Request &resp);

    void retreivePoseCovariance(
        const double &dt,
        const double &fr,
        const double &fl,
        const double &bl,
        const double &br,
        const double &fr_v,
        const double &fl_v,
        const double &bl_v,
        const double &br_v);

    void retreiveVelocityCovariance(
        const double &fr,
        const double &fl,
        const double &bl,
        const double &br,
        const double &fr_v,
        const double &fl_v,
        const double &bl_v,
        const double &br_v);

    Eigen::Matrix3d m_odometry_calib_mat = Eigen::Matrix3d::Zero(3, 3);
    Eigen::Matrix3d m_pose_covariance = Eigen::Matrix3d::Zero(3, 3);
    Eigen::Matrix3d m_vel_covariance = Eigen::Matrix3d::Zero(3, 3);
    Eigen::MatrixXd m_control_covariance = Eigen::MatrixXd::Zero(8, 8);

    double m_velocity_covariance_multiplier;
    double m_steering_covariance;
    double m_vel_covariance_minimum;

    double m_radius_multiplier;
    double m_original_radius;
    bool m_calculate_pose_covariance;
    ros::Publisher m_pub_odom;

    double m_average_velocity_variation;
    double m_average_steering_variation;
    int m_variation_average_count = 0;

    bool m_add_noise;
    bool m_check_maximum_deviation;

    ros::ServiceServer m_broadcast_toggle_service;

    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> m_ddr;

    double m_x, m_y, m_theta;
    bool m_publish_odom, m_broadcast_transform;
    tf::Quaternion m_q;
    ros::NodeHandle m_nh, m_pnh;

    std::string m_world_frame, m_base_frame;
    ros::Subscriber m_reset_odom_sub;
    tf::TransformBroadcaster m_broadcaster;

    std::default_random_engine m_generator;
};

#endif
