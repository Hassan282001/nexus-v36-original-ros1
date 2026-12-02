#include <chrono>
#include <thread>
#include "kinematic_base.hpp"

KinematicBase::~KinematicBase()
{
}

KinematicBase::KinematicBase(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh)
{

    m_reset_odom_sub = m_nh.subscribe("reset_odom", 1, &KinematicBase::resetOdomCb, this);
    p_steering_only = m_pnh.param("p_steering_only", false);

    m_velocity_covariance_multiplier = m_pnh.param("velocity_covariance_multiplier", 1.0);
    m_radius_multiplier = m_pnh.param("radius_multiplier", 1);

    m_steering_covariance = m_pnh.param("steering_covariance", 0.01);
    m_check_maximum_deviation = m_pnh.param("check_maximum_deviation", false);

    m_vel_covariance_minimum = m_pnh.param("vel_covariance_minimum", 1e-4);
    m_calculate_pose_covariance = m_pnh.param("calculate_pose_covariance", false);

    p_kp.radius = m_pnh.param("radius", 0.404);
    m_original_radius = p_kp.radius;

    p_kp.da_fl = m_pnh.param("da_fl", 0.0);
    p_kp.da_bl = m_pnh.param("da_bl", 0.0);
    p_kp.da_br = m_pnh.param("da_br", 0.0);
    p_kp.da_fr = m_pnh.param("da_fr", 0.0);


    p_kp.offset_x = m_pnh.param("caster_x", 1.143);
    p_kp.offset_y = m_pnh.param("caster_y", 0.8382);
    p_kp.K = 4 * pow(p_kp.offset_x, 2) + 4 * pow(p_kp.offset_y, 2);

    p_kp.c1 = m_pnh.param("c1", 1.0);
    p_kp.c2 = m_pnh.param("c2", 0.0);
    p_kp.c3 = m_pnh.param("c3", 0.0);
    p_kp.c4 = m_pnh.param("c4", 0.0);
    p_kp.c5 = m_pnh.param("c5", 1.0);
    p_kp.c6 = m_pnh.param("c6", 0.0);
    p_kp.c7 = m_pnh.param("c7", 0.0);
    p_kp.c8 = m_pnh.param("c8", 0.0);
    p_kp.c9 = m_pnh.param("c9", 1.0);

    m_odometry_calib_mat(0, 0) = p_kp.c1;
    m_odometry_calib_mat(0, 1) = p_kp.c2;
    m_odometry_calib_mat(0, 2) = p_kp.c3;
    m_odometry_calib_mat(1, 0) = p_kp.c4;
    m_odometry_calib_mat(1, 1) = p_kp.c5;
    m_odometry_calib_mat(1, 2) = p_kp.c6;
    m_odometry_calib_mat(2, 0) = p_kp.c7;
    m_odometry_calib_mat(2, 1) = p_kp.c8;
    m_odometry_calib_mat(2, 2) = p_kp.c9;

    m_add_noise = m_pnh.param("add_noise", false);

    p_limit_acceleration = m_pnh.param("limit_acceleration", true);

    p_debug = m_pnh.param("debug", false);

    p_first_iteration = true;

    m_publish_odom = m_pnh.param("publish_odom", true);
    if (m_publish_odom)
    {
        m_pub_odom = m_nh.advertise<nav_msgs::Odometry>("odom", 1);
    }

    m_broadcast_transform = m_pnh.param("broadcast_transform", false);
    m_world_frame = m_pnh.param<std::string>("world_frame", "odom");
    m_base_frame = m_pnh.param<std::string>("base_frame", "base_footprint");

    p_prev_fr_a = 0;
    p_prev_fl_a = 0;
    p_prev_br_a = 0;
    p_prev_bl_a = 0;

    m_x = 0;
    m_y = 0;
    m_theta = 0;

    p_current_fr = 0;
    p_current_fl = 0;
    p_current_br = 0;
    p_current_bl = 0;
    p_current_fr_wheel = 0;
    p_current_fl_wheel = 0;
    p_current_br_wheel = 0;
    p_current_bl_wheel = 0;

    p_first = true;

    m_broadcast_toggle_service = m_nh.advertiseService("toggle_odom_broadcast", &KinematicBase::toggleBroadcastCB, this);

    m_ddr.reset(new ddynamic_reconfigure::DDynamicReconfigure(m_pnh));
    setupDdreconfigureParams();

    ROS_INFO("Initialized kinematic base controller!");
}

void KinematicBase::setupDdreconfigureParams()
{

    m_ddr->registerVariable<double>("velocity_covariance_multiplier", m_velocity_covariance_multiplier, boost::bind(&KinematicBase::varianceCb, this, _1), "velocity_covariance_multiplier", 0.00001, 5.0);
    m_ddr->registerVariable<double>("steering_covariance", m_steering_covariance, boost::bind(&KinematicBase::steeringVarianceCb, this, _1), "steering_covariance", 0.00001, 1.0);
    m_ddr->registerVariable<double>("radius_multiplier", m_radius_multiplier, boost::bind(&KinematicBase::radiusMultiplierCb, this, _1), "radius_multiplier", 0.8, 1.2);

    m_ddr->publishServicesTopics();
}

void KinematicBase::varianceCb(double value)
{
    m_velocity_covariance_multiplier = value;
}

void KinematicBase::steeringVarianceCb(double value)
{
    m_steering_covariance = value;
}

void KinematicBase::radiusMultiplierCb(double value)
{
    m_radius_multiplier = value;
    p_kp.radius = m_original_radius*m_radius_multiplier;
}

void KinematicBase::resetOdomCb(const std_msgs::Bool &msg)
{

    m_x = 0;
    m_y = 0;
    m_theta = 0;

    m_pose_covariance = Eigen::Matrix3d::Zero(3, 3);
    m_vel_covariance = Eigen::Matrix3d::Zero(3, 3);
    m_control_covariance = Eigen::MatrixXd::Zero(8, 8);
}

void KinematicBase::getVelocity(const double &fr, const double &fl, const double &bl, const double &br, const double &fr_v, const double &fl_v, const double &bl_v, const double &br_v, double &bodyvx, double &bodyvy, double &w) const
{

    double fl_v_mul_rad_mult = fl_v ;
    double bl_v_mul_rad_mult = bl_v ;

    double cos_fl = cos(fl + p_kp.da_fl);
    double sin_fl = sin(fl + p_kp.da_fl);
    double cos_bl = cos(bl + p_kp.da_bl);
    double sin_bl = sin(bl + p_kp.da_bl);
    double cos_br = cos(br + p_kp.da_br);
    double sin_br = sin(br + p_kp.da_br);
    double cos_fr = cos(fr + p_kp.da_fr);
    double sin_fr = sin(fr + p_kp.da_fr);

    if (f_fr_v_ && f_fl_v_ && f_bl_v_ && f_br_v_)
    {
        bodyvx = 0.25 *
             (p_kp.radius * cos_fl * fl_v_mul_rad_mult + 
              p_kp.radius * cos_bl * bl_v_mul_rad_mult + 
              p_kp.radius * cos_br * br_v + 
              p_kp.radius * cos_fr * fr_v);

        bodyvy = 0.25 *
                (p_kp.radius * sin_fl * fl_v_mul_rad_mult + 
                p_kp.radius * sin_bl * bl_v_mul_rad_mult + 
                p_kp.radius * sin_br * br_v + 
                p_kp.radius * sin_fr * fr_v);

        double w_hat_0 = -p_kp.radius * cos_fl * fl_v_mul_rad_mult - 
                        p_kp.radius * cos_bl * bl_v_mul_rad_mult + 
                        p_kp.radius * cos_br * br_v + 
                        p_kp.radius * cos_fr * fr_v;

        double w_hat_1 = +p_kp.radius * sin_fl * fl_v_mul_rad_mult - 
                        p_kp.radius * sin_bl * bl_v_mul_rad_mult - 
                        p_kp.radius * sin_br * br_v + 
                        p_kp.radius * sin_fr * fr_v;

        w = (p_kp.offset_y * w_hat_0 + p_kp.offset_x * w_hat_1) / p_kp.K;
        
    }
    else if (f_fl_v_ && f_bl_v_ && f_br_v_)
    {
        bodyvx = 0.33 *
             (p_kp.radius * cos_fl * fl_v_mul_rad_mult + 
              p_kp.radius * cos_bl * bl_v_mul_rad_mult + 
              p_kp.radius * cos_br * br_v);

        bodyvy = 0.33 *
                (p_kp.radius * sin_fl * fl_v_mul_rad_mult + 
                p_kp.radius * sin_bl * bl_v_mul_rad_mult + 
                p_kp.radius * sin_br * br_v);
        
        double w_hat_0 = -p_kp.radius * cos_fl * fl_v_mul_rad_mult - 
                        p_kp.radius * cos_bl * bl_v_mul_rad_mult + 
                        p_kp.radius * cos_br * br_v;

        double w_hat_1 = +p_kp.radius * sin_fl * fl_v_mul_rad_mult - 
                        p_kp.radius * sin_bl * bl_v_mul_rad_mult - 
                        p_kp.radius * sin_br * br_v;

        w = (p_kp.offset_y * w_hat_0 + p_kp.offset_x * w_hat_1) / (p_kp.K * 0.75);

    }
    else if (f_fr_v_ && f_bl_v_ && f_br_v_)
    {
        bodyvx = 0.33 *
             (
              p_kp.radius * cos_bl * bl_v_mul_rad_mult + 
              p_kp.radius * cos_br * br_v + 
              p_kp.radius * cos_fr * fr_v);

        bodyvy = 0.33 *
                ( 
                p_kp.radius * sin_bl * bl_v_mul_rad_mult + 
                p_kp.radius * sin_br * br_v + 
                p_kp.radius * sin_fr * fr_v);

        double w_hat_0 = 
                        -p_kp.radius * cos_bl * bl_v_mul_rad_mult + 
                        p_kp.radius * cos_br * br_v + 
                        p_kp.radius * cos_fr * fr_v;

        double w_hat_1 = 
                        -p_kp.radius * sin_bl * bl_v_mul_rad_mult - 
                        p_kp.radius * sin_br * br_v + 
                        p_kp.radius * sin_fr * fr_v;

        w = (p_kp.offset_y * w_hat_0 + p_kp.offset_x * w_hat_1) / (p_kp.K * 0.75);
        
    }
    else if (f_fr_v_ && f_fl_v_ && f_br_v_)
    {
        bodyvx = 0.33 *
             (p_kp.radius * cos_fl * fl_v_mul_rad_mult + 
              p_kp.radius * cos_br * br_v + 
              p_kp.radius * cos_fr * fr_v);

        bodyvy = 0.33 *
                (p_kp.radius * sin_fl * fl_v_mul_rad_mult +
                p_kp.radius * sin_br * br_v + 
                p_kp.radius * sin_fr * fr_v);

        double w_hat_0 = -p_kp.radius * cos_fl * fl_v_mul_rad_mult +
                        p_kp.radius * cos_br * br_v + 
                        p_kp.radius * cos_fr * fr_v;

        double w_hat_1 = +p_kp.radius * sin_fl * fl_v_mul_rad_mult -
                        p_kp.radius * sin_br * br_v + 
                        p_kp.radius * sin_fr * fr_v;

        w = (p_kp.offset_y * w_hat_0 + p_kp.offset_x * w_hat_1) / (p_kp.K * 0.75);
        
    }
    else if (f_fr_v_ && f_fl_v_ && f_bl_v_)
    {
        bodyvx = 0.33 *
             (p_kp.radius * cos_fl * fl_v_mul_rad_mult + 
              p_kp.radius * cos_bl * bl_v_mul_rad_mult + 
              p_kp.radius * cos_fr * fr_v);

        bodyvy = 0.33 *
                (p_kp.radius * sin_fl * fl_v_mul_rad_mult + 
                p_kp.radius * sin_bl * bl_v_mul_rad_mult + 
                p_kp.radius * sin_fr * fr_v);

        double w_hat_0 = -p_kp.radius * cos_fl * fl_v_mul_rad_mult - 
                        p_kp.radius * cos_bl * bl_v_mul_rad_mult + 
                        p_kp.radius * cos_fr * fr_v;

        double w_hat_1 = +p_kp.radius * sin_fl * fl_v_mul_rad_mult - 
                        p_kp.radius * sin_bl * bl_v_mul_rad_mult +
                        p_kp.radius * sin_fr * fr_v;

        w = (p_kp.offset_y * w_hat_0 + p_kp.offset_x * w_hat_1) / (p_kp.K * 0.75);
    }
    
}

void KinematicBase::addNoise(double &v, const double &covariance)
{
    double mu = v;
    double std_dev = sqrt(covariance);

    if (m_check_maximum_deviation)
    {
        double p_debugv = v;
        do
        {
            p_debugv += 0.0001;
        } while (((p_debugv - mu) / std_dev) < 2);

        std::cout << "maximum deviation " << p_debugv - mu << '\n';
    }

    std::normal_distribution<double> distribution(mu, std_dev);
    do
    {
        v = distribution(m_generator);
    } while (((v - mu) / std_dev) > 2);
}
void KinematicBase::publishOdom(const ros::Time &now)
{

    double dt = now.toSec() - p_last_time_feedback.toSec();
    if (dt <= 0)
    {
        ROS_ERROR("[KinematicBase::publishOdom]: dt should never be less than or equal to zero in feedback!");
    }
    double fl = (p_current_fl + p_last_fl) / 2.0;
    double bl = (p_current_bl + p_last_bl) / 2.0;
    double br = (p_current_br + p_last_br) / 2.0;
    double fr = (p_current_fr + p_last_fr) / 2.0;

    double fr_v;
    double fl_v;
    double bl_v;
    double br_v;
    
    if (f_fl_v_) fl_v = (p_current_fl_wheel + p_last_fl_wheel) / 2.0;
    if (f_bl_v_) bl_v = (p_current_bl_wheel + p_last_bl_wheel) / 2.0;
    if (f_br_v_) br_v = (p_current_br_wheel + p_last_br_wheel) / 2.0;
    if (f_fr_v_) fr_v = (p_current_fr_wheel + p_last_fr_wheel) / 2.0;

    double v_x, v_y, bodyvx, bodyvy, w;

    if (m_add_noise)
    {
        std::cout << "fl bl br fr fl_v bl_v br_v fr_v" << '\n';
        std::cout << "before noise" << '\n';
        std::cout << fl << ' ' << bl << ' ' << br << ' ' << fr << ' ' << fl_v << ' ' << bl_v << ' ' << br_v << ' ' << fr_v << '\n';

        double fl_before = fl;
        double bl_before = bl;
        double br_before = br;
        double fr_before = fr;

        addNoise(fl, m_steering_covariance);
        addNoise(bl, m_steering_covariance);
        addNoise(br, m_steering_covariance);
        addNoise(fr, m_steering_covariance);

        double fl_v_before = fl_v;
        double bl_v_before = bl_v;
        double br_v_before = br_v;
        double fr_v_before = fr_v;

        addNoise(fl_v, m_velocity_covariance_multiplier * fabs(fl_v));
        addNoise(bl_v, m_velocity_covariance_multiplier * fabs(bl_v));
        addNoise(br_v, m_velocity_covariance_multiplier * fabs(br_v));
        addNoise(fr_v, m_velocity_covariance_multiplier * fabs(fr_v));

        if (fabs(fl_v) > 1e-3 && fabs(bl_v) > 1e-3 && fabs(br_v) > 1e-3 && fabs(fr_v) > 1e-3)
        {
            m_variation_average_count++;

            m_average_steering_variation = (m_average_steering_variation * (m_variation_average_count - 1) + (fabs(fl - fl_before) + fabs(bl - bl_before) + fabs(br - br_before) + fabs(fr - fr_before)) / 4) / m_variation_average_count;
            std::cout << "m_average_steering_variation " << m_average_steering_variation << '\n';

            m_average_velocity_variation = (m_average_velocity_variation * (m_variation_average_count - 1) + (fabs(fl_v - fl_v_before) + fabs(bl_v - bl_v_before) + fabs(br_v - br_v_before) + fabs(fr_v - fr_v_before)) / 4) / m_variation_average_count;
            std::cout << "m_average_velocity_variation " << m_average_velocity_variation << '\n';
        }

        std::cout << "after noise" << '\n';
        std::cout << fl << ' ' << bl << ' ' << br << ' ' << fr << ' ' << fl_v << ' ' << bl_v << ' ' << br_v << ' ' << fr_v << '\n';
        std::cout << '\n';
    }

    getVelocity(fr, fl, bl, br, fr_v, fl_v, bl_v, br_v, bodyvx, bodyvy, w);

    Eigen::Matrix<double, 3, 1> v;
    v(0, 0) = bodyvx;
    v(1, 0) = bodyvy;
    v(2, 0) = w;

    Eigen::Matrix<double, 3, 1> mv = m_odometry_calib_mat * v;

    double dx, dy, dtheta;
    dx = mv(0, 0) * dt;
    dy = mv(1, 0) * dt;

    Eigen::Matrix<double, 3, 1> dp;
    dp << dx, dy, 0;

    Eigen::Quaterniond qd = Eigen::Quaterniond(Eigen::AngleAxisd(m_theta, Eigen::Vector3d::UnitZ()));

    dp = qd.toRotationMatrix() * dp;
    dx = dp(0, 0);
    dy = dp(1, 0);
    dtheta = mv(2, 0) * dt;

    m_x += dx;
    m_y += dy;
    m_theta += dtheta;

    normalize_angle(m_theta);
    m_q.setRPY(0, 0, m_theta);

    if (m_publish_odom)
    {

        nav_msgs::Odometry odom_msg;
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = m_world_frame;
        odom_msg.child_frame_id = m_base_frame;

        odom_msg.pose.pose.position.x = m_x;
        odom_msg.pose.pose.position.y = m_y;
        odom_msg.pose.pose.position.z = 0;
        odom_msg.pose.pose.orientation.x = m_q[0];
        odom_msg.pose.pose.orientation.y = m_q[1];
        odom_msg.pose.pose.orientation.z = m_q[2];
        odom_msg.pose.pose.orientation.w = m_q[3];

        odom_msg.twist.twist.linear.x = mv(0, 0);
        odom_msg.twist.twist.linear.y = mv(1, 0);
        odom_msg.twist.twist.angular.z = mv(2, 0);

        m_control_covariance(0, 0) = m_steering_covariance;
        m_control_covariance(1, 1) = m_steering_covariance;
        m_control_covariance(2, 2) = m_steering_covariance;
        m_control_covariance(3, 3) = m_steering_covariance;
        m_control_covariance(4, 4) = m_velocity_covariance_multiplier * fabs(fr_v);
        m_control_covariance(5, 5) = m_velocity_covariance_multiplier * fabs(fl_v);
        m_control_covariance(6, 6) = m_velocity_covariance_multiplier * fabs(bl_v);
        m_control_covariance(7, 7) = m_velocity_covariance_multiplier * fabs(br_v);

        if (m_control_covariance(4, 4) < m_vel_covariance_minimum)
            m_control_covariance(4, 4) = m_vel_covariance_minimum;
        if (m_control_covariance(5, 5) < m_vel_covariance_minimum)
            m_control_covariance(5, 5) = m_vel_covariance_minimum;
        if (m_control_covariance(6, 6) < m_vel_covariance_minimum)
            m_control_covariance(6, 6) = m_vel_covariance_minimum;
        if (m_control_covariance(7, 7) < m_vel_covariance_minimum)
            m_control_covariance(7, 7) = m_vel_covariance_minimum;

        if (m_calculate_pose_covariance)
        {
            retreivePoseCovariance(dt, fr, fl, bl, br, fr_v, fl_v, bl_v, br_v);

            odom_msg.pose.covariance[0] = m_pose_covariance(0, 0); // xx
            odom_msg.pose.covariance[1] = m_pose_covariance(0, 1); // xy
            // odom_msg.pose.covariance[2] = 1e-15;//xz

            // odom_msg.pose.covariance[3] = 1e-15;//xroll
            // odom_msg.pose.covariance[4] = 1e-15;//xpitch
            odom_msg.pose.covariance[5] = m_pose_covariance(0, 2); // xyaw

            odom_msg.pose.covariance[6] = m_pose_covariance(1, 0); // yx
            odom_msg.pose.covariance[7] = m_pose_covariance(1, 1); // yy
            // odom_msg.pose.covariance[8] = 1e-15;//yz

            // odom_msg.pose.covariance[9] = 1e-15;//yroll
            // odom_msg.pose.covariance[10] = 1e-15;//ypitch
            odom_msg.pose.covariance[11] = m_pose_covariance(1, 2); // yyaw

            // odom_msg.pose.covariance[12] = odom_msg.pose.covariance[13] = odom_msg.pose.covariance[14] = odom_msg.pose.covariance[15] = odom_msg.pose.covariance[16] = odom_msg.pose.covariance[17] = 1e-15;//z
            // odom_msg.pose.covariance[18] = odom_msg.pose.covariance[19] = odom_msg.pose.covariance[20] = odom_msg.pose.covariance[21] = odom_msg.pose.covariance[22] = odom_msg.pose.covariance[23] = 1e-15;//z
            // odom_msg.pose.covariance[24] = odom_msg.pose.covariance[25] = odom_msg.pose.covariance[26] = odom_msg.pose.covariance[27] = odom_msg.pose.covariance[28] = odom_msg.pose.covariance[29] = 1e-15;//z

            odom_msg.pose.covariance[30] = m_pose_covariance(2, 0); // yaw x
            odom_msg.pose.covariance[31] = m_pose_covariance(2, 1); // yaw y
            // odom_msg.pose.covariance[32] = 1e-15; //yaw z

            // odom_msg.pose.covariance[33] = 1e-15;//yaw roll
            // odom_msg.pose.covariance[34] = 1e-15;//yaw pitch
            odom_msg.pose.covariance[35] = m_pose_covariance(2, 2); // yaw yaw
        }

        retreiveVelocityCovariance(fr, fl, bl, br, fr_v, fl_v, bl_v, br_v);

        odom_msg.twist.covariance[0] = m_vel_covariance(0, 0);
        odom_msg.twist.covariance[1] = m_vel_covariance(0, 1);
        // odom_msg.twist.covariance[2] = 1e-15;//xz

        // odom_msg.twist.covariance[3] = 1e-15;//xroll
        // odom_msg.twist.covariance[4] = 1e-15;//xpitch
        odom_msg.twist.covariance[5] = m_vel_covariance(0, 2); // xyaw

        odom_msg.twist.covariance[6] = m_vel_covariance(1, 0); // yx
        odom_msg.twist.covariance[7] = m_vel_covariance(1, 1); // yy
        // odom_msg.twist.covariance[8] = 1e-15;//yz

        // odom_msg.twist.covariance[9] = 1e-15;//yroll
        // odom_msg.twist.covariance[10] = 1e-15;//ypitch
        odom_msg.twist.covariance[11] = m_vel_covariance(1, 2); // yyaw

        // odom_msg.twist.covariance[12] = odom_msg.twist.covariance[13] = odom_msg.twist.covariance[14] = odom_msg.twist.covariance[15] = odom_msg.twist.covariance[16] = odom_msg.twist.covariance[17] = 1e-15;//z
        // odom_msg.twist.covariance[18] = odom_msg.twist.covariance[19] = odom_msg.twist.covariance[20] = odom_msg.twist.covariance[21] = odom_msg.twist.covariance[22] = odom_msg.twist.covariance[23] = 1e-15;//z
        // odom_msg.twist.covariance[24] = odom_msg.twist.covariance[25] = odom_msg.twist.covariance[26] = odom_msg.twist.covariance[27] = odom_msg.twist.covariance[28] = odom_msg.twist.covariance[29] = 1e-15;//z

        odom_msg.twist.covariance[30] = m_vel_covariance(2, 0); // yaw x
        odom_msg.twist.covariance[31] = m_vel_covariance(2, 1); // yaw y
        // odom_msg.twist.covariance[32] = 1e-15; //yaw z

        // odom_msg.twist.covariance[33] = 1e-15;//yaw roll
        // odom_msg.twist.covariance[34] = 1e-15; //yaw pitch
        odom_msg.twist.covariance[35] = m_vel_covariance(2, 2); // yaw yaw

        m_pub_odom.publish(odom_msg);
    }

    if (m_broadcast_transform)
    {
        m_broadcaster.sendTransform(tf::StampedTransform(tf::Transform(m_q, tf::Vector3(m_x, m_y, 0.0)), now,
                                                         m_world_frame, m_base_frame));
    }
}

void KinematicBase::retreivePoseCovariance(
    const double &dt,
    const double &fr,
    const double &fl,
    const double &bl,
    const double &br,
    const double &fr_v,
    const double &fl_v,
    const double &bl_v,
    const double &br_v)
{
    Eigen::Matrix3d grad_pose_wrt_state;

    odometry_jacobians::jacobian_pose_wrt_pose(bl, bl_v, br, br_v,
                                               p_kp.c1, p_kp.c2, p_kp.c3, p_kp.c4, p_kp.c5, p_kp.c6, p_kp.da_bl,
                                               p_kp.da_fl, p_kp.da_br, p_kp.da_fr, dt, fl, fl_v,
                                               fr, fr_v, p_kp.offset_x, p_kp.offset_y, p_kp.radius,
                                               p_kp.radius, p_kp.radius, p_kp.radius, 1,
                                               m_theta, grad_pose_wrt_state);

    Eigen::MatrixXd grad_pose_wrt_control;

    odometry_jacobians::jacobian_pose_wrt_control(bl, bl_v, br, br_v,
                                                  p_kp.c1, p_kp.c2, p_kp.c3, p_kp.c4, p_kp.c5, p_kp.c6, p_kp.c7,
                                                  p_kp.c8, p_kp.c9, p_kp.da_bl, p_kp.da_fl, p_kp.da_br, p_kp.da_fr,
                                                  dt, fl, fl_v, fr, fr_v, p_kp.offset_x,
                                                  p_kp.offset_y, p_kp.radius, p_kp.radius, p_kp.radius, p_kp.radius,
                                                  1, m_theta, grad_pose_wrt_control);

    m_pose_covariance = grad_pose_wrt_state * m_pose_covariance * grad_pose_wrt_state.transpose() + grad_pose_wrt_control * m_control_covariance * grad_pose_wrt_control.transpose();

    if (!is_pd(m_pose_covariance))
    {
        m_pose_covariance = nearest_pd(m_pose_covariance);
    }
}

void KinematicBase::retreiveVelocityCovariance(
    const double &fr,
    const double &fl,
    const double &bl,
    const double &br,
    const double &fr_v,
    const double &fl_v,
    const double &bl_v,
    const double &br_v)
{

    Eigen::MatrixXd grad_vel_wrt_control;

    odometry_jacobians::jacobian_velocity_wrt_control(bl, bl_v, br,
                                                      br_v, p_kp.c1, p_kp.c2, p_kp.c3, p_kp.c4, p_kp.c5, p_kp.c6,
                                                      p_kp.c7, p_kp.c8, p_kp.c9, p_kp.da_bl, p_kp.da_fl, p_kp.da_br,
                                                      p_kp.da_fr, fl, fl_v, fr, fr_v, p_kp.offset_x, p_kp.offset_y,
                                                      p_kp.radius, p_kp.radius, p_kp.radius, p_kp.radius,
                                                      1, grad_vel_wrt_control);

    m_vel_covariance = grad_vel_wrt_control * m_control_covariance * grad_vel_wrt_control.transpose();

    if (!is_pd(m_vel_covariance))
    {
        m_vel_covariance = nearest_pd(m_vel_covariance);
    }
}

bool KinematicBase::toggleBroadcastCB(nexus_base_controller::toggleBroadcast::Request &rqt, nexus_base_controller::toggleBroadcast::Request &resp)
{
    m_broadcast_transform = rqt.enable;
    return true;
}
