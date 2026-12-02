
#include <cmath>
#include <string>
#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <std_msgs/Float64.h>
#include <eigen3/Eigen/Dense>

#include <tf/transform_listener.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

#include <nav_msgs/Odometry.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include "interface_2d.h"

#include <atomic>
#include <math.h>
using namespace sensor_msgs;
using namespace message_filters;

void fillCovarianceFromOdometry(Eigen::Matrix3d &variance, const nav_msgs::Odometry::ConstPtr &odom_msg)
{
    variance(0, 0) = odom_msg->pose.covariance[0];
    variance(0, 1) = odom_msg->pose.covariance[1];
    variance(0, 2) = odom_msg->pose.covariance[2];
    variance(1, 0) = odom_msg->pose.covariance[6];
    variance(1, 1) = odom_msg->pose.covariance[7];
    variance(1, 2) = odom_msg->pose.covariance[8];
    variance(2, 0) = odom_msg->pose.covariance[12];
    variance(2, 1) = odom_msg->pose.covariance[13];
    variance(2, 2) = odom_msg->pose.covariance[14];
}

class GPSTwoAntenna
{

private:
    tf::TransformListener listener_;
    tf::TransformBroadcaster broadcaster_;

    ros::NodeHandle nh_, pnh_;

    std::string base_frame_;
    std::string front_frame_;
    std::string back_frame_;
    std::string left_gps_frame_;
    std::string right_gps_frame_;

    std::string world_frame_;

    std::atomic_bool _is_initialized_time_base;
    ros::Time _ros_time_base;
    double _gps_time_base;

    bool relative_;
    Eigen::Matrix4d first_inverse_ = Eigen::Matrix4d::Identity();

    message_filters::Subscriber<nav_msgs::Odometry> left_sub_;
    message_filters::Subscriber<nav_msgs::Odometry> right_sub_;

    bool broadcast_transform_;

    typedef message_filters::sync_policies::ApproximateTime<nav_msgs::Odometry, nav_msgs::Odometry> m_approximate_policy;
    message_filters::Synchronizer<m_approximate_policy> *m_approximate_synchronizer;
    typedef message_filters::sync_policies::ExactTime<nav_msgs::Odometry, nav_msgs::Odometry> m_exact_policy;
    message_filters::Synchronizer<m_exact_policy> *m_exact_synchronizer;

    ros::Publisher gps_pub_;
    ros::Publisher front_gps_pub_;
    ros::Publisher back_gps_pub_;

    Eigen::Matrix4d PoseFromGPSs(const Eigen::Vector3d &left_gps_position, const Eigen::Vector3d &right_gps_position, const nav_msgs::Odometry::ConstPtr &left_odom, const nav_msgs::Odometry::ConstPtr &right_odom, Eigen::MatrixXd &pose_variance);

    Eigen::Vector3d l_b_to_gps;
    Eigen::Vector3d r_b_to_gps;

    bool getBaseToGpsFrame();
    double extrinsic_angle_;
    Eigen::Matrix4d l_base_to_gps_inv;
    Eigen::Matrix4d base_to_front_transform;
    Eigen::Matrix4d base_to_back_transform;
    const double pi_div_2 = M_PI / 2;

public:
    GPSTwoAntenna(ros::NodeHandle &, ros::NodeHandle &);
    ~GPSTwoAntenna();
    void callback(const nav_msgs::Odometry::ConstPtr &left, const nav_msgs::Odometry::ConstPtr &right);
    bool getTranslation(const std::string &from, const std::string &to, tf::Vector3 &);
};

GPSTwoAntenna::~GPSTwoAntenna()
{
    delete m_approximate_synchronizer;
}

bool GPSTwoAntenna::getTranslation(const std::string &from, const std::string &to, tf::Vector3 &translation)
{

    tf::StampedTransform transform;

    try
    {
        listener_.waitForTransform(from, to,
                                   ros::Time(0), ros::Duration(10));
        listener_.lookupTransform(from, to,
                                  ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
        ROS_ERROR("[GPSTwoAntenna]: %s", ex.what());
        return false;
    }

    translation = transform.getOrigin();
    return true;
}

Eigen::Matrix4d GPSTwoAntenna::PoseFromGPSs(const Eigen::Vector3d &left_gps_position, const Eigen::Vector3d &right_gps_position, const nav_msgs::Odometry::ConstPtr &left_odom, const nav_msgs::Odometry::ConstPtr &right_odom, Eigen::MatrixXd &pose_variance)
{
    Eigen::Matrix4d robot_pose, gps_frame_pose;

    Eigen::Vector3d l_to_r;
    l_to_r = left_gps_position - right_gps_position;
    double enu_angle = atan2(l_to_r(1), l_to_r(0));

    enu_angle = enu_angle - pi_div_2;
    enu_angle += (pi_div_2 - extrinsic_angle_);

    Eigen::Matrix4d l_world_to_gps;
    l_world_to_gps << cos(enu_angle), -sin(enu_angle), 0, left_gps_position(0),
        sin(enu_angle), cos(enu_angle), 0, left_gps_position(1),
        0, 0, 1, left_gps_position(2),
        0, 0, 0, 1;

    Eigen::Matrix4d l_world_to_base = l_world_to_gps * l_base_to_gps_inv;

    Eigen::Matrix3d left_variance = Eigen::Matrix3d::Zero();
    fillCovarianceFromOdometry(left_variance, left_odom);
    Eigen::Matrix3d right_variance = Eigen::Matrix3d::Zero();
    fillCovarianceFromOdometry(right_variance, right_odom);

    Eigen::MatrixXd J_left;
    Eigen::MatrixXd J_right;

    getJacobians(l_b_to_gps(0), l_b_to_gps(1),
                 left_gps_position(0), left_gps_position(1),
                 right_gps_position(0), right_gps_position(1),
                 extrinsic_angle_, J_left, J_right);

    pose_variance = Eigen::MatrixXd::Zero(3, 3);
    pose_variance = J_left * left_variance * J_left.transpose() +
                    J_right * right_variance * J_right.transpose();

    return l_world_to_base;
}

bool GPSTwoAntenna::getBaseToGpsFrame()
{

    tf::Vector3 left_base_to_gps;
    if (!getTranslation(base_frame_, left_gps_frame_, left_base_to_gps))
        return false;

    tf::Vector3 right_base_to_gps;
    if (!getTranslation(base_frame_, right_gps_frame_, right_base_to_gps))
        return false;

    Eigen::Vector3d l_to_r_ext;
    l_b_to_gps << left_base_to_gps.getX(), left_base_to_gps.getY(), left_base_to_gps.getZ();
    r_b_to_gps << right_base_to_gps.getX(), right_base_to_gps.getY(), right_base_to_gps.getZ();

    l_to_r_ext = l_b_to_gps - r_b_to_gps;

    extrinsic_angle_ = atan2(l_to_r_ext(1), l_to_r_ext(0));

    l_base_to_gps_inv << 1, 0, 0, -l_b_to_gps(0),
        0, 1, 0, -l_b_to_gps(1),
        0, 0, 1, -l_b_to_gps(2),
        0, 0, 0, 1;

    tf::Vector3 base_to_front;
    if (!getTranslation(base_frame_, front_frame_, base_to_front))
        return false;

    tf::Vector3 base_to_back;
    if (!getTranslation(base_frame_, back_frame_, base_to_back))
        return false;

    this->base_to_front_transform.setIdentity();
    base_to_front_transform(0, 3) = base_to_front[0];
    base_to_front_transform(1, 3) = base_to_front[1];
    base_to_front_transform(2, 3) = base_to_front[2];

    this->base_to_back_transform.setIdentity();
    base_to_back_transform(0, 3) = base_to_back[0];
    base_to_back_transform(1, 3) = base_to_back[1];
    base_to_back_transform(2, 3) = base_to_back[2];

    return true;
}

GPSTwoAntenna::GPSTwoAntenna(ros::NodeHandle &nh, ros::NodeHandle &pnh) : nh_(nh), pnh_(pnh), _is_initialized_time_base(false)
{

    pnh_.param<std::string>("base_frame", base_frame_, "base_footprint");
    pnh_.param<std::string>("front_frame", front_frame_, "front_footprint");
    pnh_.param<std::string>("back_frame", back_frame_, "back_footprint");
    pnh_.param<std::string>("left_gps_frame", left_gps_frame_, "gps_left");
    pnh_.param<std::string>("right_gps_frame", right_gps_frame_, "gps_right");
    pnh_.param<bool>("relative", relative_, false);

    pnh_.param<std::string>("world_frame", world_frame_, "odom");
    pnh_.param<bool>("broadcast_transform", broadcast_transform_, false);

    if (!getBaseToGpsFrame())
    {
        ROS_FATAL("Failed to Initialize GPS Two Antenna Node");
        return;
    }

    left_sub_.subscribe(nh_, "gps_left/rtkfix", 1);
    right_sub_.subscribe(nh_, "gps_right/rtkfix", 1);

    gps_pub_ = nh_.advertise<nav_msgs::Odometry>("gps_position", 1);
    front_gps_pub_ = nh_.advertise<nav_msgs::Odometry>("gps_position/front", 1);
    back_gps_pub_ = nh_.advertise<nav_msgs::Odometry>("gps_position/back", 1);

    // m_approximate_synchronizer = new message_filters::Synchronizer<m_approximate_policy>(m_approximate_policy(5), left_sub_, right_sub_);
    // m_approximate_synchronizer->registerCallback(boost::bind(&GPSTwoAntenna::callback, this, _1, _2));

    m_exact_synchronizer = new message_filters::Synchronizer<m_exact_policy>(m_exact_policy(5), left_sub_, right_sub_);
    m_exact_synchronizer->registerCallback(boost::bind(&GPSTwoAntenna::callback, this, _1, _2));

    ROS_INFO("GPSTwoAntenna Initialized!");
}

void GPSTwoAntenna::callback(const nav_msgs::Odometry::ConstPtr &left, const nav_msgs::Odometry::ConstPtr &right)
{
    ROS_INFO_ONCE("[GPSTwoAntenna]: callback");
    double l_t = left->header.stamp.toSec();

    bool placeholder_false(false);
    if (_is_initialized_time_base.compare_exchange_strong(placeholder_false, true))
    {
        _ros_time_base = ros::Time::now();
        _gps_time_base = l_t;
    }

    double elapsed_s = l_t - _gps_time_base;
    ros::Time av;
    av.fromSec(_ros_time_base.toSec() + elapsed_s);

    Eigen::Vector3d leftv(left->pose.pose.position.x, left->pose.pose.position.y, left->pose.pose.position.z);
    Eigen::Vector3d rightv(right->pose.pose.position.x, right->pose.pose.position.y, right->pose.pose.position.z);

    Eigen::MatrixXd pose_variance;
    Eigen::Matrix4d pose = PoseFromGPSs(leftv, rightv, left, right, pose_variance);

    if (relative_)
    {
        first_inverse_ = pose.inverse();
        relative_ = false;
    }

    pose = first_inverse_ * pose;

    Eigen::Matrix3d rotation = pose.block<3, 3>(0, 0);
    tf::Matrix3x3 r;

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            r[i][j] = rotation(i, j);
        }
    }

    tf::Vector3 t;
    t.setX(pose(0, 3));
    t.setY(pose(1, 3));
    // t.setZ(pose(2, 3));
    t.setZ(0);

    Eigen::Matrix4d front = pose * base_to_front_transform;
    Eigen::Matrix4d back = pose * base_to_back_transform;

    tf::Transform world_to_base;
    world_to_base.setOrigin(t);
    world_to_base.setBasis(r);

    nav_msgs::Odometry odom_msg;
    nav_msgs::Odometry back_odom_msg;
    nav_msgs::Odometry front_odom_msg;
    odom_msg.header.frame_id = world_frame_;
    odom_msg.child_frame_id = base_frame_;

    if (broadcast_transform_)
    {
        broadcaster_.sendTransform(tf::StampedTransform(world_to_base, av, world_frame_, base_frame_));
    }

    odom_msg.header.stamp = av;

    odom_msg.pose.pose.position.x = t.getX();
    odom_msg.pose.pose.position.y = t.getY();
    odom_msg.pose.pose.position.z = t.getZ();
    front_odom_msg.pose.pose.position.x = front(0, 3);
    front_odom_msg.pose.pose.position.y = front(1, 3);
    front_odom_msg.pose.pose.position.z = front(2, 3);
    back_odom_msg.pose.pose.position.x = back(0, 3);
    back_odom_msg.pose.pose.position.y = back(1, 3);
    back_odom_msg.pose.pose.position.z = back(2, 3);

    tf::Quaternion q;
    r.getRotation(q);

    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();

    odom_msg.pose.covariance[0] = pose_variance(0, 0);
    odom_msg.pose.covariance[1] = pose_variance(0, 1);
    odom_msg.pose.covariance[5] = pose_variance(0, 2);

    odom_msg.pose.covariance[6] = pose_variance(1, 0);
    odom_msg.pose.covariance[7] = pose_variance(1, 1);
    odom_msg.pose.covariance[11] = pose_variance(1, 2);

    odom_msg.pose.covariance[30] = pose_variance(2, 0);
    odom_msg.pose.covariance[31] = pose_variance(2, 1);
    odom_msg.pose.covariance[35] = pose_variance(2, 2);

    front_gps_pub_.publish(front_odom_msg);
    back_gps_pub_.publish(back_odom_msg);
    gps_pub_.publish(odom_msg);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "gps_two_antenna");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    GPSTwoAntenna gps_interface(nh, pnh);
    ros::spin();
    return 0;
}
