#include <chrono>
#include <thread>
#include "base_controller_real.hpp"

BaseControllerReal::~BaseControllerReal()
{

    m_control_thread_boolean = false;
    if (m_control_thread.joinable())
        m_control_thread.join();
    cleanUp();
}

std::string map_to_string(const int state)
{

    switch (state)
    {
    case 0:
        return "STRAIGHT";
    case 1:
        return "ONSPOT";
    default:
        throw std::runtime_error("Unknown state key");
    }
}

std::string transition_map_to_string(const int state)
{

    switch (state)
    {
    case 0:
        return "T_NONE";
    case 1:
        return "STOP_ONSPOT_ROTATION";
    case 2:
        return "UNSET_ONSPOT_POSITION";
    case 3:
        return "STOP_STRAIGHT";
    case 4:
        return "SET_ONSPOT_POSITION";
    default:
        throw std::runtime_error("Unknown transition key");
    }
}


BaseControllerReal::BaseControllerReal(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh), KinematicBase(nh, pnh)
{
    p_pub_bl_r = m_nh.advertise<nexus_action_service_definition::linakP>("bl_r/command", 1);
    p_pub_br_r = m_nh.advertise<nexus_action_service_definition::linakP>("br_r/command", 1);
    p_pub_fl_r = m_nh.advertise<nexus_action_service_definition::linakP>("fl_r/command", 1);
    p_pub_fr_r = m_nh.advertise<nexus_action_service_definition::linakP>("fr_r/command", 1);

    p_pub_bl_w = m_nh.advertise<std_msgs::Float64>("bl_v/command", 1);
    p_pub_br_w = m_nh.advertise<std_msgs::Float64>("br_v/command", 1);
    p_pub_fl_w = m_nh.advertise<std_msgs::Float64>("fl_v/command", 1);
    p_pub_fr_w = m_nh.advertise<std_msgs::Float64>("fr_v/command", 1);

    m_transition_speed_threshold = m_pnh.param("transition_speed_threshold", 0.01);
    m_modify_commands = m_pnh.param("modify_commands", true);

    m_derivative_threshold = m_pnh.param<double>("derivative_threshold", 0.1);

    std::string control_mode;
    control_mode = m_pnh.param<std::string>("control_mode", "outphase");

    if (control_mode == "inphase")
    {
        m_control_mode = ControlMode::INPHASE;
        m_default_control_mode = m_control_mode;
        ROS_INFO_STREAM("Control Mode Selected " << control_mode.c_str());
    }
    else if (control_mode == "outphase")
    {
        m_control_mode = ControlMode::OUTPHASE;
        m_default_control_mode = m_control_mode;
        ROS_INFO_STREAM("Control Mode Selected " << control_mode.c_str());
    }
    else
    {
        ROS_ERROR_STREAM("Invalid Control Mode Selected " << control_mode.c_str());
        ROS_WARN("Defaulting to outphase");
        m_control_mode = ControlMode::OUTPHASE;
        m_default_control_mode = m_control_mode;
    }

    m_drive_state = STRAIGHT;
    m_prev_d_state = STRAIGHT;
    m_transition = T_NONE;

    p_sub_state = m_nh.subscribe("joint_states", 1, &BaseControllerReal::stateCb, this);
    m_wheel_transition_completed = m_nh.advertise<std_msgs::Empty>("/nexus/wheel_transition_completed", 1, true);
    m_outphase_sub = m_nh.subscribe("/nexus/outphase_steering", 1, &BaseControllerReal::outphase_cb, this);

    m_out_phase_kinematics = std::make_shared<BaseControllerOutPhase>(m_nh, m_pnh, p_kp);
    m_in_phase_kinematics = std::make_shared<BaseControllerInPhase>(m_nh, m_pnh, p_kp);
    ROS_INFO("Initialized base controller!");
}

void BaseControllerReal::initializeThread()
{
    m_control_thread_boolean = true;
    double sec_idle = 1.0;

    m_control_thread = std::thread(&BaseControllerReal::control, this, sec_idle);
}

void BaseControllerReal::cleanUp()
{

    {
        std::lock_guard<std::mutex> lock(m_out_phase_kinematics->cmd_mutex);

        m_out_phase_kinematics->m_cmd_time = ros::Time::now();

        geometry_msgs::Twist m_reset_last_cmd_outphase;
        m_out_phase_kinematics->m_cmd_outphase = m_reset_last_cmd_outphase;
        m_out_phase_kinematics->m_last_cmd_outphase = m_reset_last_cmd_outphase;
    }

    {
        std::lock_guard<std::mutex> lock(m_in_phase_kinematics->cmd_mutex);
        m_in_phase_kinematics->m_cmd_time = ros::Time::now();

        nexus_base_controller::inPhaseCommand m_reset_last_cmd_inphase;
        m_in_phase_kinematics->m_cmd_inphase = m_reset_last_cmd_inphase;
    }

    control(1.0);
    ros::Duration(1).sleep();
}

void BaseControllerReal::modifyCommands(const bool b_linear, const bool b_angular, double &fr_v, double &fl_v, double &br_v, double &bl_v, double &fr_a, double &fl_a, double &br_a, double &bl_a)
{
    m_drive_state = !b_linear && b_angular ? ONSPOT : STRAIGHT;

    if (m_drive_state == m_prev_d_state && m_transition == T_NONE)
    {
        m_transition = TransitionState::T_NONE;
        m_transition_timer.reset();

        p_prev_fr_a = fr_a;
        p_prev_fl_a = fl_a;
        p_prev_br_a = br_a;
        p_prev_bl_a = bl_a;
        return;
    }

    const TransitionState current_transition = m_transition;

    if (m_drive_state == ONSPOT)
    {
        if (m_transition == T_NONE)
        {
            m_transition = STOP_STRAIGHT;
        }
        else if (m_transition == STOP_ONSPOT_ROTATION)
        {
            m_transition = T_NONE;
        }
        else if (m_transition == UNSET_ONSPOT_POSITION)
        {
            m_transition = SET_ONSPOT_POSITION;
        }
        else if (m_transition == STOP_STRAIGHT)
        {
            m_transition = STOP_STRAIGHT;
        }
        else if (m_transition == SET_ONSPOT_POSITION)
        {
            m_transition = SET_ONSPOT_POSITION;
        }
    }
    else if ((m_drive_state == STRAIGHT))
    {
        if (m_transition == T_NONE)
        {
            m_transition = STOP_ONSPOT_ROTATION;
        }
        else if (m_transition == STOP_ONSPOT_ROTATION)
        {
            m_transition = STOP_ONSPOT_ROTATION;
        }
        else if (m_transition == UNSET_ONSPOT_POSITION)
        {
            m_transition = UNSET_ONSPOT_POSITION;
        }
        else if (m_transition == STOP_STRAIGHT)
        {
            m_transition = T_NONE;
        }
        else if (m_transition == SET_ONSPOT_POSITION)
        {
            m_transition = UNSET_ONSPOT_POSITION;
        }
    }

    if (current_transition != m_transition || !m_transition_timer.has_value())
    {
        m_transition_timer = std::make_optional(ros::Time::now().toSec());
    }

    if (p_debug)
    {
        ROS_INFO_STREAM("m_d_state " << map_to_string(m_drive_state).c_str());
        ROS_INFO_STREAM("p_state_ " << map_to_string(m_prev_d_state).c_str());
        ROS_INFO_STREAM("transition_ " << transition_map_to_string(m_transition).c_str());
        if (m_transition == SET_ONSPOT_POSITION || m_transition == UNSET_ONSPOT_POSITION)
        {
            ROS_INFO_STREAM("p_current_fr" << p_current_fr);
            ROS_INFO_STREAM("p_current_fl" << p_current_fl);
            ROS_INFO_STREAM("p_current_bl" << p_current_bl);
            ROS_INFO_STREAM("p_current_br" << p_current_br);
        }
        else
        {
            ROS_INFO_STREAM("p_current_fr_wheel" << p_current_fr_wheel);
            ROS_INFO_STREAM("p_current_fl_wheel" << p_current_fl_wheel);
            ROS_INFO_STREAM("p_current_bl_wheel" << p_current_bl_wheel);
            ROS_INFO_STREAM("p_current_br_wheel" << p_current_br_wheel);
        }
    }

    const double f_p_current_fr_wheel = fabs(p_current_fr_wheel);
    const double f_p_current_fl_wheel = fabs(p_current_fl_wheel);
    const double f_p_current_bl_wheel = fabs(p_current_bl_wheel);
    const double f_p_current_br_wheel = fabs(p_current_br_wheel);

    const double f_fr_a_m_p_current_fr = fabs(fr_a - p_current_fr);
    const double f_fl_a_m_p_current_fl = fabs(fl_a - p_current_fl);
    const double f_br_a_m_p_current_br = fabs(br_a - p_current_br);
    const double f_bl_a_m_p_current_bl = fabs(bl_a - p_current_bl);

    if (m_transition == TransitionState::STOP_STRAIGHT)
    {
        fl_v = fr_v = bl_v = br_v = 0.0;

        const bool all_wheel_under_speed_threshold = ((f_p_current_fl_wheel < m_transition_speed_threshold) && (f_p_current_bl_wheel < m_transition_speed_threshold) &&
                                                      (f_p_current_fr_wheel < m_transition_speed_threshold) && (f_p_current_br_wheel < m_transition_speed_threshold));

        if (all_wheel_under_speed_threshold)
        {
            m_transition = TransitionState::SET_ONSPOT_POSITION;
            m_transition_timer.reset();
        }
        else
        {
            if (validate_transition_timer(SET_ONSPOT_POSITION, m_prev_d_state))
            {
                fr_a = p_prev_fr_a;
                fl_a = p_prev_fl_a;
                br_a = p_prev_br_a;
                bl_a = p_prev_bl_a;
            }
        }
    }
    else if (m_transition == TransitionState::SET_ONSPOT_POSITION)
    {

        bool diff_fr = f_fr_a_m_p_current_fr < 0.05;
        bool diff_fl = f_fl_a_m_p_current_fl < 0.05;
        bool diff_br = f_br_a_m_p_current_br < 0.05;
        bool diff_bl = f_bl_a_m_p_current_bl < 0.05;

        if ((diff_fr && diff_fl && diff_br && diff_bl))
        {
            m_prev_d_state = m_drive_state;
            m_transition = T_NONE;
            m_transition_timer.reset();
            std_msgs::Empty msg;
            m_wheel_transition_completed.publish(msg);
        }
        else
        {
            if (validate_transition_timer(T_NONE, m_drive_state))
            {
                fl_v = fr_v = bl_v = br_v = 0.0;
            }
            else
            {
                std_msgs::Empty msg;
                m_wheel_transition_completed.publish(msg);
            }
        }
    }
    else if (m_transition == TransitionState::STOP_ONSPOT_ROTATION)
    {
        fl_v = fr_v = bl_v = br_v = 0.0;

        const bool all_wheel_under_speed_threshold = ((f_p_current_fl_wheel < m_transition_speed_threshold) && (f_p_current_bl_wheel < m_transition_speed_threshold) &&
                                                      (f_p_current_fr_wheel < m_transition_speed_threshold) && (f_p_current_br_wheel < m_transition_speed_threshold));

        if (all_wheel_under_speed_threshold)
        {
            m_transition = TransitionState::UNSET_ONSPOT_POSITION;
            m_transition_timer.reset();
        }
        else
        {
            if (validate_transition_timer(UNSET_ONSPOT_POSITION, m_prev_d_state))
            {
                fr_a = p_prev_fr_a;
                fl_a = p_prev_fl_a;
                br_a = p_prev_br_a;
                bl_a = p_prev_bl_a;
            }
        }
    }
    else if (m_transition == TransitionState::UNSET_ONSPOT_POSITION)
    {
        fl_v = fr_v = bl_v = br_v = 0.0;

        const bool diff_fr = f_fr_a_m_p_current_fr < 0.05;
        const bool diff_fl = f_fl_a_m_p_current_fl < 0.05;
        const bool diff_br = f_br_a_m_p_current_br < 0.05;
        const bool diff_bl = f_bl_a_m_p_current_bl < 0.05;

        if ((diff_fr && diff_fl && diff_br && diff_bl))
        {
            m_prev_d_state = m_drive_state;
            m_transition = T_NONE;
            m_transition_timer.reset();
            std_msgs::Empty msg;
            m_wheel_transition_completed.publish(msg);
        }
        else
        {
            if (!validate_transition_timer(T_NONE, m_drive_state))
            {
                std_msgs::Empty msg;
                m_wheel_transition_completed.publish(msg);
            }
        }
    }

    p_prev_fr_a = fr_a;
    p_prev_fl_a = fl_a;
    p_prev_br_a = br_a;
    p_prev_bl_a = bl_a;
}

bool BaseControllerReal::validate_transition_timer(TransitionState transition_state, DriveState drive_state)
{
    double now = ros::Time::now().toSec();
    double elapsed = now - *m_transition_timer;
    if (elapsed <= 15.0)
    {
        return true;
    }

    ROS_ERROR_STREAM("[BASE_CONTROLLER_REAL] : TRANSITION TIMER EXCEED IN TRANSITION : " << transition_map_to_string(m_transition).c_str());
    ROS_ERROR_STREAM("[BASE_CONTROLLER_REAL] : WHEEL SPEED (fr, fl, br, bl) : ( " << p_current_fr_wheel << " , " << p_current_fl_wheel << " , " << p_current_br_wheel << " , " << p_current_bl_wheel << " )");
    ROS_ERROR_STREAM("[BASE_CONTROLLER_REAL] : WHEEL POSITION (fr, fl, br, bl) : (" << p_current_fr << " , " << p_current_fl << " , " << p_current_br << " , " << p_current_bl << " )");

    m_drive_state = drive_state;
    m_transition = transition_state;
    m_transition_timer.reset();

    return false;
}

void BaseControllerReal::control(double sec_idle)
{
    ros::Rate r(20);

    while (ros::ok())
    {
        if (!m_control_thread_boolean)
            return;

        ros::Time now = ros::Time::now();
        if (now.toSec() == 0)
            continue;

        if (now.toSec() - m_last_outphase_request > 0.5)
        {
            m_control_mode = m_default_control_mode;
        }

        bool b_linear, b_angular;
        double fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a;

        if (m_control_mode == ControlMode::OUTPHASE)
        {
            std::lock_guard<std::mutex> lock(m_out_phase_kinematics->cmd_mutex);

            if ((now - m_out_phase_kinematics->m_cmd_time).toSec() > sec_idle)
            {
                geometry_msgs::Twist o_reset_cmd;
                m_out_phase_kinematics->m_cmd_outphase = o_reset_cmd;
            }

            if (!p_first_iteration && p_limit_acceleration)
            {
                double dt = now.toSec() - p_last_time_control.toSec();
                m_out_phase_kinematics->limitAcceleration(dt);
            }

            m_out_phase_kinematics->m_last_cmd_outphase = m_out_phase_kinematics->m_cmd_outphase;

            if (p_limit_acceleration)
            {
                p_first_iteration = false;
                p_last_time_control = now;
            }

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
        }
        else if (m_control_mode == ControlMode::INPHASE)
        {
            std::lock_guard<std::mutex> lock(m_in_phase_kinematics->cmd_mutex);

            if ((now - m_in_phase_kinematics->m_cmd_time).toSec() > sec_idle)
            {
                nexus_base_controller::inPhaseCommand o_reset_cmd;
                m_in_phase_kinematics->m_cmd_inphase = o_reset_cmd;
            }
            m_in_phase_kinematics->forwardKinematics(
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
        }

        if (m_modify_commands)
            modifyCommands(b_linear, b_angular, fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

        publishCommands(fr_v, fl_v, br_v, bl_v, fr_a, fl_a, br_a, bl_a);

        r.sleep();
    }
}

void BaseControllerReal::publishCommands(const double &fr_v, const double &fl_v, const double &br_v, const double &bl_v, const double &fr_a, const double &fl_a, const double &br_a, const double &bl_a)
{

    nexus_action_service_definition::linakP r_fr, r_fl, r_br, r_bl;
    r_fr.pos = fr_a;
    r_fl.pos = fl_a;
    r_br.pos = br_a;
    r_bl.pos = bl_a;

    p_pub_fr_r.publish(r_fr);
    p_pub_fl_r.publish(r_fl);
    p_pub_br_r.publish(r_br);
    p_pub_bl_r.publish(r_bl);

    if (!p_steering_only)
    {
        std_msgs::Float64 v_fr_v, v_fl_v, v_br_v, v_bl_v;

        v_fr_v.data = fr_v / p_kp.radius;
        v_fl_v.data = fl_v / p_kp.radius;
        v_br_v.data = br_v / p_kp.radius;
        v_bl_v.data = bl_v / p_kp.radius;

        p_pub_fr_w.publish(v_fr_v);
        p_pub_fl_w.publish(v_fl_v);
        p_pub_br_w.publish(v_br_v);
        p_pub_bl_w.publish(v_bl_v);
    }
}

void BaseControllerReal::stateCb(const sensor_msgs::JointState &msg)
{
    if (p_first)
    {

        assert(msg.name.size() == msg.position.size());
        assert(msg.name.size() == msg.velocity.size());

        for (uint16_t i = 0; i < msg.name.size(); i++)
        {

            if (msg.name[i] == "fr_r")
            {
                f_fr_r_ = true;
                p_current_fr = msg.position[i];
                p_index_fr_rot = i;
            }
            else if (msg.name[i] == "fl_r")
            {
                f_fl_r_ = true;
                p_current_fl = msg.position[i];
                p_index_fl_rot = i;
            }
            else if (msg.name[i] == "br_r")
            {
                f_br_r_ = true;
                p_current_br = msg.position[i];
                p_index_br_rot = i;
            }
            else if (msg.name[i] == "bl_r")
            {
                f_bl_r_ = true;
                p_current_bl = msg.position[i];
                p_index_bl_rot = i;
            }
            else if (msg.name[i] == "fr_v")
            {
                f_fr_v_ = true;
                p_current_fr_wheel = msg.velocity[i];
                p_index_fr_whe = i;
            }
            else if (msg.name[i] == "fl_v")
            {
                f_fl_v_ = true;
                p_current_fl_wheel = msg.velocity[i];
                p_index_fl_whe = i;
            }
            else if (msg.name[i] == "br_v")
            {
                f_br_v_ = true;
                p_current_br_wheel = msg.velocity[i];
                p_index_br_whe = i;
            }
            else if (msg.name[i] == "bl_v")
            {
                f_bl_v_ = true;
                p_current_bl_wheel = msg.velocity[i];
                p_index_bl_whe = i;
            }
        }

        if (!(f_fr_r_ && f_fl_r_ && f_bl_r_ && f_br_r_))
        {
            throw std::runtime_error("not enough steering joint data found");
        }

        p_first = false;
    }
    else
    {

        p_current_fr = msg.position[p_index_fr_rot];
        p_current_fl = msg.position[p_index_fl_rot];
        p_current_br = msg.position[p_index_br_rot];
        p_current_bl = msg.position[p_index_bl_rot];

        if (f_fr_v_) p_current_fr_wheel = msg.velocity[p_index_fr_whe];
        if (f_fl_v_) p_current_fl_wheel = msg.velocity[p_index_fl_whe];
        if (f_bl_v_) p_current_bl_wheel = msg.velocity[p_index_bl_whe];
        if (f_br_v_) p_current_br_wheel = msg.velocity[p_index_br_whe];

        publishOdom(msg.header.stamp);
    }

    p_last_time_feedback = msg.header.stamp;
    p_last_fl = p_current_fl;
    p_last_bl = p_current_bl;
    p_last_br = p_current_br;
    p_last_fr = p_current_fr;

    if (f_fl_v_) p_last_fl_wheel = p_current_fl_wheel;
    if (f_bl_v_) p_last_bl_wheel = p_current_bl_wheel;
    if (f_br_v_) p_last_br_wheel = p_current_br_wheel;
    if (f_fr_v_) p_last_fr_wheel = p_current_fr_wheel;
}

void BaseControllerReal::outphase_cb(const std_msgs::Bool &msg)
{
    m_control_mode = msg.data ? OUTPHASE : INPHASE;
    m_last_outphase_request = ros::Time::now().toSec();
}
