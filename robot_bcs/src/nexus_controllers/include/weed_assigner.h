#ifndef WEED_ASSIGNER_H_
#define WEED_ASSIGNER_H_

#include <cmath>
#include <ros/ros.h>
#include "std_msgs/Float64.h"
#include "std_msgs/Bool.h"
#include <nexus_msgs/objectPoints.h>
#include "codian_manager.h"
#include "tf/transform_listener.h"
#include <actionlib/client/simple_action_client.h>
#include <actionlib/client/terminal_state.h>

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <optional>
#include <mutex>
#include "kinematics_constants.hpp"

#include <nexus_velocity_manager/VelocityAction.h>
#include <nexus_velocity_manager/VelocityGoal.h>

#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include "vertical_pad_setter.h"
#include <nav_msgs/Odometry.h>
#include "target_projection.hpp"

class WeedAssigner
{
public:
    WeedAssigner(ros::NodeHandle &, ros::NodeHandle &);
    ~WeedAssigner();
    void callback(const nexus_msgs::objectPoints::ConstPtr &weed_msg, const nexus_msgs::objectPoints::ConstPtr &crop_msg);
    void callback_wo(const nexus_msgs::objectPoints::ConstPtr &weed_msg);
    void callback_co(const nexus_msgs::objectPoints::ConstPtr &crop_msg);

    void process(const nexus_msgs::objectPoints::ConstPtr &weed_msg, const nexus_msgs::objectPoints::ConstPtr &crop_msg);

private:
    void setAssignments(std::vector<nexus_msgs::objectPoint> &boxes, std::vector<bool>& , bool &, const std::string&);
    bool readParams();
    bool transformDeltaToBase(const double &xb, const double &yb, const double &zb, double &x, double &y, double &z) const;
    bool transformBaseToDelta(const double &xb, const double &yb, const double &zb, double &x, double &y, double &z) const;

    bool getRequiredDeltaMotion(const double &xb, const double &yb, const double &zb, double &x, double &y, double &z) const;
    void setupDdreconfigureParams();

    void gripperOffsetX(double v);
    void gripperOffsetY(double v);

    void odomCb(const nav_msgs::OdometryConstPtr &msg);

    void objectExclusionLeft(double v);
    void objectExclusionRight(double v);
    void objectExclusionLeftEnable(bool v);
    void objectExclusionRightEnable(bool v);
    bool objectInReducedWorkArea(nexus_msgs::objectPoint object);

    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> m_ddr;

    bool m_visualize_assignments;
    bool m_visualize_working_area;
    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;

    bool m_weed_slam;
    bool m_crop_slam;

    message_filters::Subscriber<nexus_msgs::objectPoints> m_weed_sub;
    message_filters::Subscriber<nexus_msgs::objectPoints> m_crop_sub;

    ros::Subscriber m_weed_only_sub;
    ros::Subscriber m_crop_only_sub;

    typedef message_filters::sync_policies::ExactTime<nexus_msgs::objectPoints, nexus_msgs::objectPoints> m_exact_policy;
    message_filters::Synchronizer<m_exact_policy> *m_exact_synchronizer;

    std::string m_parent_frame;
    ros::Time m_stampCurrentUpdate;

    ros::Publisher m_state_viz_pub;

    ros::Publisher m_delta_weed_pub;
    ros::Publisher m_delta_crop_pub;

    std::string m_delta_frame_name;

    bool m_modulate_velocity;
    double m_modulate_velocity_threshold_sq;
    bool m_slow_down_state = false;

    std::string m_delta_gripper_frame_name;
    std::string m_delta_end_effector_frame_name;
    double m_gripper_offset_x, m_gripper_offset_y, m_gripper_offset_z;
    double m_gripper_offset_x_initial, m_gripper_offset_y_initial, m_gripper_offset_z_initial;

    double m_initial_offset_x, m_initial_offset_y;

    double m_left_exclusion, m_right_exclusion;
    double m_left_exclusion_offset, m_right_exclusion_offset;
    bool m_left_exclusion_enabled, m_right_exclusion_enabled;
    ros::Publisher m_left_exclusion_publisher, m_right_exclusion_publisher;
    ros::Publisher m_left_exclusion_enable_publisher, m_right_exclusion_enable_publisher;

    std::vector<nexus_msgs::objectPoint> m_weed_landmarks;
    std::vector<nexus_msgs::objectPoint> m_crop_landmarks;

    tf::TransformListener m_listener;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_velocity_manager::VelocityAction>> m_velocity_robot_client;

    CodianManager m_codian_manager;
    
    std::unique_ptr<VerticalPadConfig> m_vertical_pad_handler;
    
    ros::Subscriber m_odom_sub;
    std::optional<nav_msgs::Odometry> m_odom;

};

#endif
