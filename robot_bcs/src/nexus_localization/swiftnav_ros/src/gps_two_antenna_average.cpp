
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

#include <math.h>
using namespace sensor_msgs;
using namespace message_filters;

Eigen::Vector4d quaternionAverage(std::vector<Eigen::Vector4d> quaternions)
{
    if (quaternions.size() == 0)
    {
        std::cerr << "Error trying to calculate the average quaternion of an empty set!\n";
        return Eigen::Vector4d::Zero();
    }

    // first build a 4x4 matrix which is the elementwise sum of the product of each quaternion with itself
    Eigen::Matrix4d A = Eigen::Matrix4d::Zero();

    for (int q = 0; q < quaternions.size(); ++q)
        A += quaternions[q] * quaternions[q].transpose();

    // normalise with the number of quaternions
    A /= quaternions.size();

    // Compute the SVD of this 4x4 matrix
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);

    Eigen::VectorXd singularValues = svd.singularValues();
    Eigen::MatrixXd U = svd.matrixU();

    // find the eigen vector corresponding to the largest eigen value
    int largestEigenValueIndex;
    float largestEigenValue;
    bool first = true;

    for (int i = 0; i < singularValues.rows(); ++i)
    {
        if (first)
        {
            largestEigenValue = singularValues(i);
            largestEigenValueIndex = i;
            first = false;
        }
        else if (singularValues(i) > largestEigenValue)
        {
            largestEigenValue = singularValues(i);
            largestEigenValueIndex = i;
        }
    }

    Eigen::Vector4d average;
    average(0) = U(0, largestEigenValueIndex);
    average(1) = U(1, largestEigenValueIndex);
    average(2) = U(2, largestEigenValueIndex);
    average(3) = U(3, largestEigenValueIndex);

    return average;
}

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

class GPSTwoAntennaAverage
{

private:
    tf::TransformListener listener_;
    tf::TransformBroadcaster broadcaster_;

    ros::NodeHandle nh_, pnh_;

    std::string base_frame_;
    std::string left_gps_frame_;
    std::string right_gps_frame_;
    std::string mid_gps_frame_;

    std::string world_frame_;

    message_filters::Subscriber<nav_msgs::Odometry> left_sub_;
    message_filters::Subscriber<nav_msgs::Odometry> right_sub_;
    message_filters::Subscriber<nav_msgs::Odometry> mid_sub_;

    bool broadcast_transform_;

    typedef message_filters::sync_policies::ApproximateTime<nav_msgs::Odometry, nav_msgs::Odometry, nav_msgs::Odometry> m_approximate_policy;
    message_filters::Synchronizer<m_approximate_policy> *m_approximate_synchronizer;

    typedef message_filters::sync_policies::ExactTime<nav_msgs::Odometry, nav_msgs::Odometry, nav_msgs::Odometry> m_exact_policy;
    message_filters::Synchronizer<m_exact_policy> *m_exact_synchronizer;

    ros::Publisher gps_pub_;
    bool relative_;
    Eigen::Matrix4d first_inverse_ = Eigen::Matrix4d::Identity();
    std::atomic_bool _is_initialized_time_base;
    ros::Time _ros_time_base;
    double _gps_time_base;

    Eigen::Matrix4d PoseFromGPSs(const Eigen::Vector3d &left_gps_position, const Eigen::Vector3d &right_gps_position, const Eigen::Vector3d &mid_gps_position, const nav_msgs::Odometry::ConstPtr &left_odom, const nav_msgs::Odometry::ConstPtr &right_odom, const nav_msgs::Odometry::ConstPtr &mid_odom, Eigen::MatrixXd &pose_variance);

    Eigen::Vector3d l_b_to_gps;
    Eigen::Vector3d r_b_to_gps;
    Eigen::Vector3d m_b_to_gps;

    bool getBaseToGpsFrame();
    double extrinsic_angle_lr_;
    double extrinsic_angle_lm_;
    double extrinsic_angle_rm_;

    Eigen::Matrix4d l_base_to_gps_inv;
    Eigen::Matrix4d r_base_to_gps_inv;
    const double pi_div_2 = M_PI / 2;

public:
    GPSTwoAntennaAverage(ros::NodeHandle &, ros::NodeHandle &);
    ~GPSTwoAntennaAverage();
    void callback(const nav_msgs::Odometry::ConstPtr &left, const nav_msgs::Odometry::ConstPtr &right, const nav_msgs::Odometry::ConstPtr &mid);
    bool getTranslation(const std::string &from, const std::string &to, tf::Vector3 &);
};

GPSTwoAntennaAverage::~GPSTwoAntennaAverage()
{
    delete m_approximate_synchronizer;
}

bool GPSTwoAntennaAverage::getTranslation(const std::string &from, const std::string &to, tf::Vector3 &translation)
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
        ROS_ERROR("[GPSTwoAntennaAverage]: %s", ex.what());
        return false;
    }

    translation = transform.getOrigin();
    return true;
}

Eigen::Matrix4d GPSTwoAntennaAverage::PoseFromGPSs(const Eigen::Vector3d &left_gps_position, const Eigen::Vector3d &right_gps_position, const Eigen::Vector3d &mid_gps_position, const nav_msgs::Odometry::ConstPtr &left_odom, const nav_msgs::Odometry::ConstPtr &right_odom, const nav_msgs::Odometry::ConstPtr &mid_odom, Eigen::MatrixXd &pose_variance)
{
    Eigen::Matrix4d robot_pose, gps_frame_pose;

    double enu_angle;

    Eigen::Vector3d l_to_r;
    l_to_r = left_gps_position - right_gps_position;
    enu_angle = atan2(l_to_r(1), l_to_r(0));
    enu_angle = enu_angle - pi_div_2;
    enu_angle += (pi_div_2 - extrinsic_angle_lr_);

    Eigen::Matrix4d world_to_gps;
    world_to_gps << cos(enu_angle), -sin(enu_angle), 0, left_gps_position(0),
        sin(enu_angle), cos(enu_angle), 0, left_gps_position(1),
        0, 0, 1, left_gps_position(2),
        0, 0, 0, 1;

    Eigen::Matrix4d l_world_to_base_lr = world_to_gps * l_base_to_gps_inv;

    Eigen::Vector3d l_to_m;
    l_to_m = left_gps_position - mid_gps_position;
    enu_angle = atan2(l_to_m(1), l_to_m(0));
    enu_angle = enu_angle - pi_div_2;
    enu_angle += (pi_div_2 - extrinsic_angle_lm_);

    world_to_gps << cos(enu_angle), -sin(enu_angle), 0, left_gps_position(0),
        sin(enu_angle), cos(enu_angle), 0, left_gps_position(1),
        0, 0, 1, left_gps_position(2),
        0, 0, 0, 1;

    Eigen::Matrix4d l_world_to_base_lm = world_to_gps * l_base_to_gps_inv;

    Eigen::Vector3d r_to_m;
    r_to_m = right_gps_position - mid_gps_position;
    enu_angle = atan2(r_to_m(1), r_to_m(0));
    enu_angle = enu_angle - pi_div_2;
    enu_angle += (pi_div_2 - extrinsic_angle_rm_);

    world_to_gps << cos(enu_angle), -sin(enu_angle), 0, right_gps_position(0),
        sin(enu_angle), cos(enu_angle), 0, right_gps_position(1),
        0, 0, 1, right_gps_position(2),
        0, 0, 0, 1;
    Eigen::Matrix4d l_world_to_base_rm = world_to_gps * r_base_to_gps_inv;

    Eigen::Matrix4d world_to_base = Eigen::Matrix4d::Zero();

    world_to_base(0, 3) = (l_world_to_base_lr(0, 3) + l_world_to_base_lm(0, 3) + l_world_to_base_rm(0, 3)) / 3.0;
    world_to_base(1, 3) = (l_world_to_base_lr(1, 3) + l_world_to_base_lm(1, 3) + l_world_to_base_rm(1, 3)) / 3.0;
    world_to_base(2, 3) = (l_world_to_base_lr(2, 3) + l_world_to_base_lm(2, 3) + l_world_to_base_rm(2, 3)) / 3.0;
    world_to_base(3, 3) = 1;

    Eigen::Quaterniond q_lr(l_world_to_base_lr.block<3, 3>(0, 0));
    Eigen::Quaterniond q_lm(l_world_to_base_lm.block<3, 3>(0, 0));
    Eigen::Quaterniond q_rm(l_world_to_base_rm.block<3, 3>(0, 0));

    std::vector<Eigen::Vector4d> qs;

    Eigen::Vector4d q1;
    q1 << q_lr.w(), q_lr.x(), q_lr.y(), q_lr.z();
    Eigen::Vector4d q2;
    q2 << q_lm.w(), q_lm.x(), q_lm.y(), q_lm.z();
    Eigen::Vector4d q3;
    q3 << q_rm.w(), q_rm.x(), q_rm.y(), q_rm.z();

    qs.push_back(q1);
    qs.push_back(q2);
    qs.push_back(q3);

    Eigen::Vector4d qa = quaternionAverage(qs);
    Eigen::Quaterniond q_a(qa(0), qa(1), qa(2), qa(3));

    world_to_base.block<3, 3>(0, 0) = q_a.toRotationMatrix();

    Eigen::Matrix3d left_variance = Eigen::Matrix3d::Zero();
    fillCovarianceFromOdometry(left_variance, left_odom);
    Eigen::Matrix3d right_variance = Eigen::Matrix3d::Zero();
    fillCovarianceFromOdometry(right_variance, right_odom);
    Eigen::Matrix3d mid_variance = Eigen::Matrix3d::Zero();
    fillCovarianceFromOdometry(mid_variance, mid_odom);

    Eigen::MatrixXd J_left;
    Eigen::MatrixXd J_right;
    Eigen::MatrixXd J_mid;

    pose_variance = Eigen::MatrixXd::Zero(3, 3);

    getJacobians(l_b_to_gps(0), l_b_to_gps(1),
                 left_gps_position(0), left_gps_position(1),
                 right_gps_position(0), right_gps_position(1),
                 extrinsic_angle_lr_, J_left, J_right);

    pose_variance += J_left * left_variance * J_left.transpose() +
                     J_right * right_variance * J_right.transpose();

    getJacobians(l_b_to_gps(0), l_b_to_gps(1),
                 left_gps_position(0), left_gps_position(1),
                 mid_gps_position(0), mid_gps_position(1),
                 extrinsic_angle_lm_, J_left, J_mid);

    pose_variance += J_left * left_variance * J_left.transpose() +
                     J_mid * mid_variance * J_mid.transpose();

    getJacobians(r_b_to_gps(0), r_b_to_gps(1),
                 right_gps_position(0), right_gps_position(1),
                 mid_gps_position(0), mid_gps_position(1),
                 extrinsic_angle_rm_, J_right, J_mid);

    pose_variance += J_right * right_variance * J_right.transpose() +
                     J_mid * mid_variance * J_mid.transpose();

    pose_variance /= 3;

    return world_to_base;
}

bool GPSTwoAntennaAverage::getBaseToGpsFrame()
{

    tf::Vector3 left_base_to_gps;
    if (!getTranslation(base_frame_, left_gps_frame_, left_base_to_gps))
        return false;

    tf::Vector3 right_base_to_gps;
    if (!getTranslation(base_frame_, right_gps_frame_, right_base_to_gps))
        return false;

    tf::Vector3 mid_base_to_gps;
    if (!getTranslation(base_frame_, mid_gps_frame_, mid_base_to_gps))
        return false;

    Eigen::Vector3d l_to_r_ext;
    Eigen::Vector3d l_to_m_ext;
    Eigen::Vector3d r_to_m_ext;

    l_b_to_gps << left_base_to_gps.getX(), left_base_to_gps.getY(), left_base_to_gps.getZ();
    r_b_to_gps << right_base_to_gps.getX(), right_base_to_gps.getY(), right_base_to_gps.getZ();
    m_b_to_gps << mid_base_to_gps.getX(), mid_base_to_gps.getY(), mid_base_to_gps.getZ();

    l_to_r_ext = l_b_to_gps - r_b_to_gps;
    l_to_m_ext = l_b_to_gps - m_b_to_gps;
    r_to_m_ext = r_b_to_gps - m_b_to_gps;

    extrinsic_angle_lr_ = atan2(l_to_r_ext(1), l_to_r_ext(0));
    extrinsic_angle_lm_ = atan2(l_to_m_ext(1), l_to_m_ext(0));
    extrinsic_angle_rm_ = atan2(r_to_m_ext(1), r_to_m_ext(0));

    l_base_to_gps_inv << 1, 0, 0, -l_b_to_gps(0),
        0, 1, 0, -l_b_to_gps(1),
        0, 0, 1, -l_b_to_gps(2),
        0, 0, 0, 1;

    r_base_to_gps_inv << 1, 0, 0, -r_b_to_gps(0),
        0, 1, 0, -r_b_to_gps(1),
        0, 0, 1, -r_b_to_gps(2),
        0, 0, 0, 1;

    return true;
}

GPSTwoAntennaAverage::GPSTwoAntennaAverage(ros::NodeHandle &nh, ros::NodeHandle &pnh) : nh_(nh), pnh_(pnh), _is_initialized_time_base(false)
{

    pnh_.param<std::string>("base_frame", base_frame_, "base_footprint");
    pnh_.param<std::string>("left_gps_frame", left_gps_frame_, "gps_left");
    pnh_.param<std::string>("right_gps_frame", right_gps_frame_, "gps_right");
    pnh_.param<std::string>("mid_gps_frame", mid_gps_frame_, "gps_mid");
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
    mid_sub_.subscribe(nh_, "gps_mid/rtkfix", 1);

    gps_pub_ = nh_.advertise<nav_msgs::Odometry>("gps_position", 1);

    // m_approximate_synchronizer = new message_filters::Synchronizer<m_approximate_policy>(m_approximate_policy(5), left_sub_, right_sub_, mid_sub_);
    // m_approximate_synchronizer->registerCallback(boost::bind(&GPSTwoAntennaAverage::callback, this, _1, _2, _3));

    m_exact_synchronizer = new message_filters::Synchronizer<m_exact_policy>(m_exact_policy(5), left_sub_, right_sub_, mid_sub_);
    m_exact_synchronizer->registerCallback(boost::bind(&GPSTwoAntennaAverage::callback, this, _1, _2, _3));

    ROS_INFO("GPSTwoAntennaAverage Initialized!");
}

void GPSTwoAntennaAverage::callback(const nav_msgs::Odometry::ConstPtr &left, const nav_msgs::Odometry::ConstPtr &right, const nav_msgs::Odometry::ConstPtr &mid)
{
    ROS_INFO_ONCE("[GPSTwoAntennaAverage]: callback");
    Eigen::Vector3d leftv(left->pose.pose.position.x, left->pose.pose.position.y, left->pose.pose.position.z);
    Eigen::Vector3d rightv(right->pose.pose.position.x, right->pose.pose.position.y, right->pose.pose.position.z);
    Eigen::Vector3d midv(mid->pose.pose.position.x, mid->pose.pose.position.y, mid->pose.pose.position.z);

    Eigen::MatrixXd pose_variance;
    Eigen::Matrix4d pose = PoseFromGPSs(leftv, rightv, midv, left, right, mid, pose_variance);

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

    tf::Transform world_to_base;
    world_to_base.setOrigin(t);
    world_to_base.setBasis(r);

    nav_msgs::Odometry odom_msg;
    odom_msg.header.frame_id = world_frame_;
    odom_msg.child_frame_id = base_frame_;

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

    if (broadcast_transform_)
    {
        broadcaster_.sendTransform(tf::StampedTransform(world_to_base, av, world_frame_, base_frame_));
    }

    odom_msg.header.stamp = av;

    odom_msg.pose.pose.position.x = t.getX();
    odom_msg.pose.pose.position.y = t.getY();
    odom_msg.pose.pose.position.z = t.getZ();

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

    gps_pub_.publish(odom_msg);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "gps_two_antenna_average");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    GPSTwoAntennaAverage gps_interface(nh, pnh);
    ros::spin();
    return 0;
}
