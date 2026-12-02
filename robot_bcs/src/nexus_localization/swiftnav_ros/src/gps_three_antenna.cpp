#include "gps_three_antenna.hpp"

void fillCovarianceFromOdometry(Eigen::Matrix3d& variance, const nav_msgs::Odometry::ConstPtr& odom_msg)
{
  variance(0,0) = odom_msg->pose.covariance[0];
  variance(0,1) = odom_msg->pose.covariance[1];
  variance(0,2) = odom_msg->pose.covariance[2];
  variance(1,0) = odom_msg->pose.covariance[6];
  variance(1,1) = odom_msg->pose.covariance[7];
  variance(1,2) = odom_msg->pose.covariance[8];
  variance(2,0) = odom_msg->pose.covariance[12];
  variance(2,1) = odom_msg->pose.covariance[13];
  variance(2,2) = odom_msg->pose.covariance[14];
}

GPSThreeAntenna::~GPSThreeAntenna(){
  delete m_exact_synchronizer;
}

bool GPSThreeAntenna::getTranslation(const std::string& from, const std::string& to, tf::Vector3& translation)
{

    tf::StampedTransform transform;

    try{
      listener_.waitForTransform(from, to,  
                               ros::Time(0), ros::Duration(10));
      listener_.lookupTransform(from, to,  
                               ros::Time(0), transform);
    }
    catch (tf::TransformException ex){
      ROS_ERROR("[GPSThreeAntenna]: %s",ex.what());
      return false;
    }

    translation = transform.getOrigin();
    return true;

}

bool GPSThreeAntenna::getBaseToGpsFrame(Eigen::Matrix4d& base_to_gps_frame){

    tf::Vector3 base_to_left_translation_;
    if (!getTranslation(base_frame_, left_gps_frame_, base_to_left_translation_))
      return false;

    tf::Vector3 base_to_right_translation_;
    if (!getTranslation(base_frame_, right_gps_frame_, base_to_right_translation_))
      return false;

    tf::Vector3 base_to_mid_translation_;
    if (!getTranslation(base_frame_, mid_gps_frame_, base_to_mid_translation_))
      return false;

    Eigen::Vector3d base_to_left(base_to_left_translation_[0], base_to_left_translation_[1], base_to_left_translation_[2]);
    Eigen::Vector3d base_to_mid(base_to_mid_translation_[0], base_to_mid_translation_[1], base_to_mid_translation_[2]);
    Eigen::Vector3d base_to_right(base_to_right_translation_[0], base_to_right_translation_[1], base_to_right_translation_[2]);

    Eigen::Vector3d left_mid = base_to_left-base_to_mid;
    Eigen::Vector3d right_mid = base_to_right-base_to_mid;

    left_mid.normalize();
    right_mid.normalize();
    Eigen::Vector3d x_axis = left_mid;
    Eigen::Vector3d z_axis = right_mid.cross(x_axis);
    z_axis.normalize();
    Eigen::Vector3d y_axis = z_axis.cross(x_axis);
    y_axis.normalize();
    
    base_to_gps_frame << x_axis[0], y_axis[0], z_axis[0], base_to_mid_translation_[0],
                         x_axis[1], y_axis[1], z_axis[1], base_to_mid_translation_[1],
                         x_axis[2], y_axis[2], z_axis[2], base_to_mid_translation_[2],
                         0, 0, 0, 1;

    tf::Vector3 base_to_front;
    if(!getTranslation(base_frame_, front_frame_, base_to_front))
      return false;

    tf::Vector3 base_to_back;
    if(!getTranslation(base_frame_, back_frame_, base_to_back))
      return false;

    this->base_to_front_transform.setIdentity();
    base_to_front_transform(0,3) = base_to_front[0];
    base_to_front_transform(1,3) = base_to_front[1];
    base_to_front_transform(2,3) = base_to_front[2];

    this->base_to_back_transform.setIdentity();
    base_to_back_transform(0,3) = base_to_back[0];
    base_to_back_transform(1,3) = base_to_back[1];
    base_to_back_transform(2,3) = base_to_back[2];

    return true;
}

Eigen::Matrix4d GPSThreeAntenna::PoseFromGPSs(const Eigen::Vector3d& left, const Eigen::Vector3d& right, const Eigen::Vector3d& mid, const nav_msgs::Odometry::ConstPtr& left_odom, const nav_msgs::Odometry::ConstPtr& right_odom, const nav_msgs::Odometry::ConstPtr& mid_odom, Eigen::MatrixXd& pose_variance)
{
  Eigen::Matrix4d robot_pose, gps_frame_pose;

  /*
  here lets add the covariance due to the subtraction operation (LINEAR)
  for left_mid: left variance (3x3) + mid variance (3x3)I 
  for right_mid: left variance (3x3) + mid variance (3x3)
  We also prepare variance of mid vector (3x3) 
  */
  Eigen::Matrix3d left_variance = Eigen::Matrix3d::Zero();
  fillCovarianceFromOdometry(left_variance, left_odom);
  Eigen::Matrix3d right_variance = Eigen::Matrix3d::Zero();
  fillCovarianceFromOdometry(right_variance, right_odom);
  Eigen::Matrix3d mid_variance = Eigen::Matrix3d::Zero();
  fillCovarianceFromOdometry(mid_variance, mid_odom);

  //call interface here
  Eigen::MatrixXd pose_wrt_left_J;
  Eigen::MatrixXd pose_wrt_right_J;
  Eigen::MatrixXd pose_wrt_mid_J;

  getJacobians(pose_wrt_left_J, pose_wrt_mid_J, pose_wrt_right_J, base_to_gps_frame_inverse_, left, mid, right);

  Eigen::Vector3d left_mid = left-mid;
  Eigen::Vector3d right_mid = right-mid;

  left_mid.normalize();

  /*
  At this point, we have left_mid_normalized variance and right_mid variance and mid variance (3x3 matrices)
  */

  Eigen::Vector3d x_axis = left_mid;
  Eigen::Vector3d z_axis = right_mid.cross(x_axis);
  Eigen::Vector3d y_axis = z_axis.cross(x_axis);

  z_axis.normalize();
  y_axis.normalize();

  gps_frame_pose << x_axis[0], y_axis[0], z_axis[0], mid[0],
                    x_axis[1], y_axis[1], z_axis[1], mid[1],
                    x_axis[2], y_axis[2], z_axis[2], mid[2],
                    0, 0, 0, 1;

  robot_pose = gps_frame_pose*base_to_gps_frame_inverse_;

  pose_variance = Eigen::MatrixXd::Zero(6,6);
  pose_variance = pose_wrt_left_J * left_variance * pose_wrt_left_J.transpose() +
                  pose_wrt_right_J * right_variance * pose_wrt_right_J.transpose() +
                  pose_wrt_mid_J * mid_variance * pose_wrt_mid_J.transpose();

  return robot_pose;
}

GPSThreeAntenna::GPSThreeAntenna(ros::NodeHandle& nh,ros::NodeHandle& pnh) : nh_(nh), pnh_(pnh), _is_initialized_time_base(false)
{
  pnh_.param<bool>("relative", relative_, false);
  pnh_.param<std::string>("base_frame", base_frame_, "base_footprint");
  pnh_.param<std::string>("front_frame", front_frame_, "front_footprint");
  pnh_.param<std::string>("back_frame", back_frame_, "back_footprint");
  pnh_.param<std::string>("left_gps_frame", left_gps_frame_, "gps_left");
  pnh_.param<std::string>("right_gps_frame", right_gps_frame_, "gps_right");
  pnh_.param<std::string>("mid_gps_frame", mid_gps_frame_, "gps_mid");

  pnh_.param<std::string>("world_frame", world_frame_, "odom");
  pnh_.param<bool>("broadcast_transform", broadcast_transform_, false);
  pnh_.param<bool>("use_covariance_message", use_covariance_message_, false);

  if (!getBaseToGpsFrame(base_to_gps_frame_))
  {
    ROS_FATAL("Failed to Initialize GPS Three Antenna Node");
    return;
  }

  base_to_gps_frame_inverse_ = base_to_gps_frame_.inverse();

  left_sub_.subscribe(nh_, "gps_left/rtkfix", 1);
  right_sub_.subscribe(nh_, "gps_right/rtkfix", 1);
  mid_sub_.subscribe(nh_, "gps_mid/rtkfix", 1);

  left_cov_sub_.subscribe(nh_, "gps_left/cov", 1);
  right_cov_sub_.subscribe(nh_, "gps_right/cov", 1);
  mid_cov_sub_.subscribe(nh_, "gps_mid/cov", 1);

  gps_pub_ = nh_.advertise<nav_msgs::Odometry>("gps_position", 1);
  front_gps_pub_ = nh_.advertise<nav_msgs::Odometry>("gps_front",1);
  back_gps_pub_ = nh_.advertise<nav_msgs::Odometry>("gps_back",1);

  //m_approximate_synchronizer = new message_filters::Synchronizer<m_approximate_policy>(m_approximate_policy(5), left_sub_, right_sub_, mid_sub_);
  //m_approximate_synchronizer->registerCallback(boost::bind(&GPSThreeAntenna::callback, this, _1, _2, _3));    

  m_exact_synchronizer = new message_filters::Synchronizer<m_exact_policy>(m_exact_policy(5), left_sub_, right_sub_, mid_sub_);
  m_exact_synchronizer->registerCallback(boost::bind(&GPSThreeAntenna::callback, this, _1, _2, _3));    

  ROS_INFO("GPSThreeAntenna Initialized!");
}

void GPSThreeAntenna::callback(const nav_msgs::Odometry::ConstPtr& left, 
                               const nav_msgs::Odometry::ConstPtr& right, 
                               const nav_msgs::Odometry::ConstPtr& mid
                               )
{
    ROS_INFO_ONCE("[GPSThreeAntenna]: callback");
    double l_t = left->header.stamp.toSec();
    
    bool placeholder_false(false);
    if (_is_initialized_time_base.compare_exchange_strong(placeholder_false, true) )
    {
      _ros_time_base = ros::Time::now();
      _gps_time_base = l_t;
    }

    double elapsed_s = l_t - _gps_time_base;
    ros::Time av;
    av.fromSec(_ros_time_base.toSec() + elapsed_s);
    
    Eigen::Vector3d leftv(left->pose.pose.position.x, left->pose.pose.position.y, left->pose.pose.position.z);
    Eigen::Vector3d rightv(right->pose.pose.position.x, right->pose.pose.position.y, right->pose.pose.position.z);
    Eigen::Vector3d midv(mid->pose.pose.position.x, mid->pose.pose.position.y, mid->pose.pose.position.z);

    Eigen::MatrixXd pose_variance;
    Eigen::Matrix4d pose;

    pose = PoseFromGPSs(leftv, rightv, midv, left, right, mid, pose_variance);
      
    if (relative_)
    {
      first_inverse_ = pose.inverse();
      relative_ = false;
    }

    pose = first_inverse_ * pose;

    Eigen::Matrix3d rotation = pose.block<3,3>(0,0);
    tf::Matrix3x3 r;

    for(int i=0; i<3; i++){
      for(int j=0; j<3; j++){
        r[i][j] =  rotation(i,j);
      }
    }

    tf::Vector3 t;
    t.setX(pose(0, 3));
    t.setY(pose(1, 3));
    t.setZ(pose(2, 3));

    Eigen::Matrix4d front =  pose * base_to_front_transform;
    Eigen::Matrix4d back = pose * base_to_back_transform;

    nav_msgs::Odometry odom_msg;
    nav_msgs::Odometry back_odom_msg;
    nav_msgs::Odometry front_odom_msg;
    odom_msg.header.frame_id = world_frame_;
    odom_msg.child_frame_id = base_frame_;
    front_odom_msg.header.frame_id = world_frame_;
    back_odom_msg.header.frame_id = world_frame_;
    front_odom_msg.child_frame_id = base_frame_;
    back_odom_msg.child_frame_id = base_frame_;
    if (broadcast_transform_)
    {
      tf::Transform world_to_base;
      world_to_base.setOrigin(t);
      world_to_base.setBasis(r);
      broadcaster_.sendTransform( tf::StampedTransform( world_to_base, av, world_frame_, base_frame_));
    }

    odom_msg.header.stamp = av;
    front_odom_msg.header.stamp = av;
    back_odom_msg.header.stamp = av;
    odom_msg.pose.pose.position.x = t.getX();
    odom_msg.pose.pose.position.y = t.getY();
    odom_msg.pose.pose.position.z = t.getZ();
    front_odom_msg.pose.pose.position.x = front(0,3);
    front_odom_msg.pose.pose.position.y = front(1,3);
    front_odom_msg.pose.pose.position.z = front(2,3);
    back_odom_msg.pose.pose.position.x = back(0,3);
    back_odom_msg.pose.pose.position.y = back(1,3);
    back_odom_msg.pose.pose.position.z = back(2,3);

    tf::Quaternion q;
    r.getRotation(q);

    odom_msg.pose.pose.orientation.x = q.x();
    odom_msg.pose.pose.orientation.y = q.y();
    odom_msg.pose.pose.orientation.z = q.z();
    odom_msg.pose.pose.orientation.w = q.w();
    front_odom_msg.pose.pose.orientation = odom_msg.pose.pose.orientation;
    back_odom_msg.pose.pose.orientation = odom_msg.pose.pose.orientation;

    for(int i = 0 ; i < 36 ; i++)
    {
      int x = i / 6;
      int y = i % 6;
      odom_msg.pose.covariance[i] = pose_variance(x,y);
    }

    front_gps_pub_.publish(front_odom_msg);
    back_gps_pub_.publish(back_odom_msg);
    gps_pub_.publish(odom_msg);
}
