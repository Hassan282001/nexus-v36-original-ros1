#ifndef BASE_CONTROLLER_SIM_H_
#define BASE_CONTROLLER_SIM_H_

#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include "kinematic_base.hpp"
#include "base_controller_outphase.hpp"

class BaseControllerSim : public KinematicBase
{
public:
    ros::NodeHandle m_nh, m_pnh;
    BaseControllerSim(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~BaseControllerSim();

    void initializeThread();

private:
    std::thread m_control_thread;
    std::atomic_bool m_control_thread_boolean;

    void control(double sec_idle);
    void cleanUp();

    void stateCb(const sensor_msgs::JointState &msg);
    void publishCommands(const double &fr_v, const double &fl_v, const double &br_v, const double &bl_v, const double &fr_a, const double &fl_a, const double &br_a, const double &bl_a);
    std::shared_ptr<BaseControllerOutPhase> m_out_phase_kinematics;
};

#endif