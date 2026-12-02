#include <chrono>
#include <thread>
#include "base_controller_sim.hpp"

BaseControllerSim::~BaseControllerSim()
{

    m_control_thread_boolean = false;
    if (m_control_thread.joinable())
        m_control_thread.join();
    cleanUp();
}

BaseControllerSim::BaseControllerSim(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh), KinematicBase(nh, pnh)
{
    p_pub_bl_r = m_nh.advertise<std_msgs::Float64>("bl_rotation_joint_position_controller/command", 1);
    p_pub_br_r = m_nh.advertise<std_msgs::Float64>("br_rotation_joint_position_controller/command", 1);
    p_pub_fl_r = m_nh.advertise<std_msgs::Float64>("fl_rotation_joint_position_controller/command", 1);
    p_pub_fr_r = m_nh.advertise<std_msgs::Float64>("fr_rotation_joint_position_controller/command", 1);

    p_pub_bl_w = m_nh.advertise<std_msgs::Float64>("bl_wheel_joint_velocity_controller/command", 1);
    p_pub_br_w = m_nh.advertise<std_msgs::Float64>("br_wheel_joint_velocity_controller/command", 1);
    p_pub_fl_w = m_nh.advertise<std_msgs::Float64>("fl_wheel_joint_velocity_controller/command", 1);
    p_pub_fr_w = m_nh.advertise<std_msgs::Float64>("fr_wheel_joint_velocity_controller/command", 1);

    p_sub_state = m_nh.subscribe("joint_states", 1, &BaseControllerSim::stateCb, this);

    m_out_phase_kinematics = std::make_shared<BaseControllerOutPhase>(m_nh, m_pnh, p_kp);

    ROS_INFO("Initialized sim base controller!");
}

void BaseControllerSim::initializeThread()
{

    m_control_thread_boolean = true;
    double sec_idle = 1.0;

    m_control_thread = std::thread(&BaseControllerSim::control, this, sec_idle);
}

void BaseControllerSim::cleanUp()
{

    m_out_phase_kinematics->m_cmd_time = ros::Time::now();
    geometry_msgs::Twist m_reset_last_cmd_outphase;
    m_out_phase_kinematics->m_cmd_outphase = m_reset_last_cmd_outphase;
    m_out_phase_kinematics->m_last_cmd_outphase = m_reset_last_cmd_outphase;

    control(1.0);
    ros::Duration(1).sleep();
}

void BaseControllerSim::control(double sec_idle)
{

    ros::Rate r(20);

    while (true)
    {
        if (!m_control_thread_boolean)
            return;

        ros::Time now = ros::Time::now();
        if (now.toSec() == 0)
            continue;

        if ((now - m_out_phase_kinematics->m_cmd_time).toSec() > sec_idle)
        {
            geometry_msgs::Twist o_reset_cmd;
            m_out_phase_kinematics->m_cmd_outphase = o_reset_cmd;
        }

        double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;
        bool b_linear, b_angular;

        if (!p_first_iteration && p_limit_acceleration)
        {
            double dt = now.toSec() - p_last_time_control.toSec();
            m_out_phase_kinematics->limitAcceleration(dt);
        }
        m_out_phase_kinematics->m_last_cmd_outphase = m_out_phase_kinematics->m_cmd_outphase;

        p_first_iteration = false;
        p_last_time_control = now;

        m_out_phase_kinematics->forwardKinematics(
            fr_v,
            fl_v,
            br_v,
            bl_v,
            fr_a,
            fl_a,
            br_a,
            bl_a,
            b_linear,
            b_angular);

        publishCommands(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

        r.sleep();
    }
}

void BaseControllerSim::publishCommands(const double &fr_v, const double &fl_v, const double &br_v, const double &bl_v, const double &fr_a, const double &fl_a, const double &br_a, const double &bl_a)
{

    std_msgs::Float64 r_fr, r_fl, r_br, r_bl;

    r_fr.data = -1 * (fr_a);
    r_fl.data = -1 * (fl_a);
    r_br.data = -1 * (br_a);
    r_bl.data = -1 * (bl_a);

    p_pub_fr_r.publish(r_fr);
    p_pub_fl_r.publish(r_fl);
    p_pub_br_r.publish(r_br);
    p_pub_bl_r.publish(r_bl);

    if (!p_steering_only)
    {
        std_msgs::Float64 v_fr_v, v_fl_v, v_br_v, v_bl_v;

        v_fr_v.data = -1 * fr_v / p_kp.radius;
        v_fl_v.data = fl_v / p_kp.radius;
        v_br_v.data = -1 * br_v / p_kp.radius;
        v_bl_v.data = bl_v / p_kp.radius;

        p_pub_fr_w.publish(v_fr_v);
        p_pub_fl_w.publish(v_fl_v);
        p_pub_br_w.publish(v_br_v);
        p_pub_bl_w.publish(v_bl_v);
    }
}
void BaseControllerSim::stateCb(const sensor_msgs::JointState &msg)
{
    if (p_first)
    {

        bool f1 = false;
        bool f2 = false;
        bool f3 = false;
        bool f4 = false;
        bool f5 = false;
        bool f6 = false;
        bool f7 = false;
        bool f8 = false;

        assert(msg.name.size() == msg.position.size());
        assert(msg.name.size() == msg.velocity.size());

        for (uint16_t i = 0; i < msg.name.size(); i++)
        {

            if (msg.name[i] == "fr_rotation_joint")
            {
                f1 = true;
                p_current_fr = -1 * (msg.position[i]);
                p_index_fr_rot = i;
            }
            else if (msg.name[i] == "fl_rotation_joint")
            {
                f2 = true;
                p_current_fl = -1 * (msg.position[i]);
                p_index_fl_rot = i;
            }
            else if (msg.name[i] == "br_rotation_joint")
            {
                f3 = true;
                p_current_br = -1 * (msg.position[i]);
                p_index_br_rot = i;
            }
            else if (msg.name[i] == "bl_rotation_joint")
            {
                f4 = true;
                p_current_bl = -1 * (msg.position[i]);
                p_index_bl_rot = i;
            }
            else if (msg.name[i] == "fr_wheel_joint")
            {
                f5 = true;
                p_current_fr_wheel = -1 * msg.velocity[i];
                p_index_fr_whe = i;
            }
            else if (msg.name[i] == "fl_wheel_joint")
            {
                f6 = true;
                p_current_fl_wheel = msg.velocity[i];
                p_index_fl_whe = i;
            }
            else if (msg.name[i] == "br_wheel_joint")
            {
                f7 = true;
                p_current_br_wheel = -1 * msg.velocity[i];
                p_index_br_whe = i;
            }
            else if (msg.name[i] == "bl_wheel_joint")
            {
                f8 = true;
                p_current_bl_wheel = msg.velocity[i];
                p_index_bl_whe = i;
            }
        }

        if (!(f1 && f2 && f3 && f4 && f5 && f6 && f7 && f8))
        {
            throw std::runtime_error("not enough joint data found");
        }

        p_first = false;
    }
    else
    {

        p_current_fr = -1 * (msg.position[p_index_fr_rot]);
        p_current_fl = -1 * (msg.position[p_index_fl_rot]);
        p_current_br = -1 * (msg.position[p_index_br_rot]);
        p_current_bl = -1 * (msg.position[p_index_bl_rot]);

        p_current_fr_wheel = -1 * msg.velocity[p_index_fr_whe];
        p_current_fl_wheel = msg.velocity[p_index_fl_whe];
        p_current_bl_wheel = msg.velocity[p_index_bl_whe];
        ;
        p_current_br_wheel = -1 * msg.velocity[p_index_br_whe];

        publishOdom(msg.header.stamp);
    }

    p_last_time_feedback = msg.header.stamp;
    p_last_fl = p_current_fl;
    p_last_bl = p_current_bl;
    p_last_br = p_current_br;
    p_last_fr = p_current_fr;

    p_last_fl_wheel = p_current_fl_wheel;
    p_last_bl_wheel = p_current_bl_wheel;
    p_last_br_wheel = p_current_br_wheel;
    p_last_fr_wheel = p_current_fr_wheel;
}
