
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
#include "interface_3d.h"

#include <atomic>

#include <math.h>
using namespace sensor_msgs;
using namespace message_filters;

class GPSThreeAntenna
{

private:
    tf::TransformListener listener_;
    tf::TransformBroadcaster broadcaster_;

    ros::NodeHandle nh_, pnh_;

    std::string base_frame_;
    std::string front_frame_;
    std::string back_frame_;
    std::string left_gps_frame_, right_gps_frame_, mid_gps_frame_;
    std::string world_frame_;

    bool relative_;

    std::atomic_bool _is_initialized_time_base;

    message_filters::Subscriber<nav_msgs::Odometry> left_sub_;
    message_filters::Subscriber<nav_msgs::Odometry> right_sub_;
    message_filters::Subscriber<nav_msgs::Odometry> mid_sub_;

    message_filters::Subscriber<nav_msgs::Odometry> left_cov_sub_;
    message_filters::Subscriber<nav_msgs::Odometry> right_cov_sub_;
    message_filters::Subscriber<nav_msgs::Odometry> mid_cov_sub_;

    Eigen::Matrix4d base_to_front_transform;
    Eigen::Matrix4d base_to_back_transform;
    ros::Time _ros_time_base;
    double _gps_time_base;

    Eigen::Matrix4d first_inverse_ = Eigen::Matrix4d::Identity();

    tf::Vector3 base_to_left_translation_;
    tf::Vector3 base_to_right_translation_;
    tf::Vector3 base_to_mid_translation_;

    // gps frame is the frame of reference that the 3 GPSs create together
    // mid (back) is the origin of this frame, mid to left is the x axis, and plane mid-left-right equals plane xy
    Eigen::Matrix4d base_to_gps_frame_;
    Eigen::Matrix4d base_to_gps_frame_inverse_;

    bool broadcast_transform_;

    ros::Publisher gps_pub_;
    ros::Publisher front_gps_pub_;
    ros::Publisher back_gps_pub_;
    bool use_covariance_message_;

    typedef message_filters::sync_policies::ApproximateTime<nav_msgs::Odometry, nav_msgs::Odometry, nav_msgs::Odometry> m_approximate_policy;
    message_filters::Synchronizer<m_approximate_policy> *m_approximate_synchronizer;

    typedef message_filters::sync_policies::ExactTime<nav_msgs::Odometry, nav_msgs::Odometry, nav_msgs::Odometry> m_exact_policy;
    message_filters::Synchronizer<m_exact_policy> *m_exact_synchronizer;

    bool getBaseToGpsFrame(Eigen::Matrix4d &base_to_gps_frame);

public:
    Eigen::Matrix4d PoseFromGPSs(const Eigen::Vector3d &left, const Eigen::Vector3d &right, const Eigen::Vector3d &mid, const nav_msgs::Odometry::ConstPtr &left_odom, const nav_msgs::Odometry::ConstPtr &right_odom, const nav_msgs::Odometry::ConstPtr &mid_odom, Eigen::MatrixXd &);

    GPSThreeAntenna(ros::NodeHandle &, ros::NodeHandle &);
    ~GPSThreeAntenna();
    void callback(const nav_msgs::Odometry::ConstPtr &left, const nav_msgs::Odometry::ConstPtr &right, const nav_msgs::Odometry::ConstPtr &mid);

    bool getTranslation(const std::string &from, const std::string &to, tf::Vector3 &);
};
