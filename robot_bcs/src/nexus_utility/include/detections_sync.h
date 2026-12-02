#ifndef DETECTIONS_SYNC_H_
#define DETECTIONS_SYNC_H_

#include <nodelet/nodelet.h>
#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>

#include "geometry_msgs/PointStamped.h"
#include "nexus_msgs/objectPoints.h"
#include "nexus_msgs/objectPoint.h"
#include "nexus_msgs/objectDetections.h"
#include "nexus_msgs/objectDetection.h"

#include <sensor_msgs/CameraInfo.h>
#include <optional>
#include <nav_msgs/Odometry.h>
#include "priority_selector.h"
#include <std_msgs/String.h>
#include "nexus_action_service_definition/pause.h"
#include <sensor_msgs/Image.h>
#include <image_transport/image_transport.h>
#include <image_transport/subscriber_filter.h>
#include <nexus_action_service_definition/floatArray.h>
#include "modern_robotics/modern_robotics.h"
#include <gtest/gtest.h>
#include <std_msgs/Bool.h>

#include <tf/transform_listener.h>

class DetectionsSync
{
public:
    DetectionsSync(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~DetectionsSync();

    bool checkElapsed();

    void cameraInfoCb(const sensor_msgs::CameraInfo &msg);

    enum VELOCITY_PROJECT_SETTING
    {
        V_FULL,
        V_X_YAW,
        V_X_Y_YAW,
        V_EXCEPT_Z
    };

    void setProjectionSetting(std::string velocity_project_setting)
    {
        if (velocity_project_setting == "v_except_z")
            m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_EXCEPT_Z;
        else if (velocity_project_setting == "v_full")
            m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_FULL;
        else if (velocity_project_setting == "v_x_yaw")
            m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_X_YAW;
        else if (velocity_project_setting == "v_x_y_yaw")
            m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_X_Y_YAW;
        else
            m_velocity_projection_setting = VELOCITY_PROJECT_SETTING::V_EXCEPT_Z;
    }

private:
    ros::Time _time_now;
    std::atomic_bool _is_initialized_time_base;
    ros::Time _time_initial;
    double _time_to_wait;
    bool _check_time;

    ros::NodeHandle m_nh, m_pnh;

    message_filters::Subscriber<nexus_msgs::objectDetections> object_subscriber_;

    std::unique_ptr<image_transport::ImageTransport> it_;

    std::optional<sensor_msgs::CameraInfo> m_camera_info;
    
    std::string m_base_frame;
    std::string m_camera_frame;
    tf::TransformListener m_listener;

    ros::Subscriber m_cam_info_sub;

    image_transport::SubscriberFilter image_subscriber_;

    message_filters::Subscriber<nav_msgs::Odometry> odom_sub_;

    bool p_debug;
    bool paused = true;

    ros::Timer state_timer;
    bool approx_time_;
    bool m_velocity_projection;
    VELOCITY_PROJECT_SETTING m_velocity_projection_setting;

    ros::Publisher sync_pub_crop_;
    ros::Publisher sync_pub_weed_;
    ros::Publisher odom_repub_;
    image_transport::Publisher image_repub_;

    typedef message_filters::sync_policies::ApproximateTime<nexus_msgs::objectDetections, nav_msgs::Odometry> MyApproximateSyncPolicy;
    std::unique_ptr<message_filters::Synchronizer<MyApproximateSyncPolicy>> approx_sync_;

    typedef message_filters::sync_policies::ApproximateTime<nexus_msgs::objectDetections, nav_msgs::Odometry, sensor_msgs::Image> MyApproximateSyncImagePolicy;
    std::unique_ptr<message_filters::Synchronizer<MyApproximateSyncImagePolicy>> approx_sync_image_;

    typedef message_filters::sync_policies::ExactTime<nexus_msgs::objectDetections, nav_msgs::Odometry> MyExactSyncPolicy;
    std::unique_ptr<message_filters::Synchronizer<MyExactSyncPolicy>> exact_sync_;

    typedef message_filters::sync_policies::ApproximateTime<nexus_msgs::objectDetections, nav_msgs::Odometry, sensor_msgs::Image> MyExactSyncImagePolicy;
    std::unique_ptr<message_filters::Synchronizer<MyExactSyncImagePolicy>> exact_sync_image_;

    ros::ServiceServer m_service_pause;
    bool image_mode;
    ros::Publisher m_detections_stamps_pub;
    ros::Subscriber m_weeding_state_subscriber;

    void syncDetectionsCb(const nexus_msgs::objectDetections::ConstPtr &, const nav_msgs::Odometry::ConstPtr &);
    void syncDetectionsImageCb(const nexus_msgs::objectDetections::ConstPtr &, const nav_msgs::Odometry::ConstPtr &, const sensor_msgs::ImageConstPtr &);
    bool pauseDetectionsCB(nexus_action_service_definition::pause::Request &rqt, nexus_action_service_definition::pause::Response &resp);
    void projectVelocity(std::vector<nexus_msgs::objectPoint> &msg, const nav_msgs::Odometry::ConstPtr &odom, const double &dt);
    void separateCropWeed(const nexus_msgs::objectPoints &in, nexus_msgs::objectPoints &weed, nexus_msgs::objectPoints &crop);
    void weedingStateCB(const std_msgs::Bool& msg);
    void translateDetectionToVector(nexus_msgs::objectPoint& object_point, uint16_t depth);
    nexus_msgs::objectPoints translateToObjectPoints(const nexus_msgs::objectDetections::ConstPtr &msg1);

};
#endif
