#ifndef LINAK_GROUP_CONTROLLER_H_
#define LINAK_GROUP_CONTROLLER_H_

#include "controllers/controller_base.h"
#include <ros/ros.h>
#include <unordered_map>
#include "utility/typedefs.h"
#include <std_msgs/Float64.h>
#include "nexus_action_service_definition/linakP.h"
#include <thread>
#include <actionlib/server/simple_action_server.h>
#include "motion_profiles/motion_profiles.h"
#include <message_filters/time_synchronizer.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include "nexus_action_service_definition/linakP.h"
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>

typedef std::unordered_map<uint8_t, std::shared_ptr<ProfilePositionLinak>> t_linak_profile_map;

class LINAKGroupController : public ControllerBase
{
public:
    LINAKGroupController(ros::NodeHandle &nh, ros::NodeHandle &pnh, const string_key_map_type &trajectory_map);
    ~LINAKGroupController();

    void setDisabled(bool d);
    string_key_map_type m_trajectory_map;

    bool m_disabled = false;
};

class FrameController : public LINAKGroupController
{
public:
    FrameController(ros::NodeHandle &nh, ros::NodeHandle &pnh, const string_key_map_type &trajectory_map);
    ~FrameController();

private:
    void differential_callback(const std_msgs::Float64 &msg);
    void absolute_callback(const std_msgs::Float64 &msg);

    std::map<uint8_t, ros::Publisher> differential_publishers;
    std::map<uint8_t, ros::Publisher> absolute_publishers;

    ros::Subscriber differential_subscriber;
    ros::Subscriber absolute_subscriber;
};

class SteeringController : public LINAKGroupController
{
public:
    SteeringController(ros::NodeHandle &nh, ros::NodeHandle &pnh, const string_key_map_type &trajectory_map, const t_linak_profile_map &profiles, const bool_map_type &polarity_map, const double_map_type &stroke_map, const double &loop_rate);
    ~SteeringController();

private:
    void steeringCallback(const nexus_action_service_definition::linakP::ConstPtr &s1, const nexus_action_service_definition::linakP::ConstPtr &s2, const nexus_action_service_definition::linakP::ConstPtr &s3, const nexus_action_service_definition::linakP::ConstPtr &s4);
    void controlLoop();
    bool checklimitCommand(double &mm_command, uint8_t nodeid);

    message_filters::Subscriber<nexus_action_service_definition::linakP> m_fr_sub;
    message_filters::Subscriber<nexus_action_service_definition::linakP> m_fl_sub;
    message_filters::Subscriber<nexus_action_service_definition::linakP> m_bl_sub;
    message_filters::Subscriber<nexus_action_service_definition::linakP> m_br_sub;

    double m_fr_command = 0;
    double m_fl_command = 0;
    double m_bl_command = 0;
    double m_br_command = 0;

    typedef message_filters::sync_policies::ExactTime<nexus_action_service_definition::linakP, nexus_action_service_definition::linakP, nexus_action_service_definition::linakP, nexus_action_service_definition::linakP> m_exact_policy;
    message_filters::Synchronizer<m_exact_policy> *m_exact_synchronizer;

    double m_sec_idle;
    ros::Time m_cmd_time;

    string_double_map_type m_offset_map;
    t_linak_profile_map m_profiles;
    std::atomic_bool m_control_loop_boolean;
    std::thread m_control_loop_thread;

    bool_map_type m_polarity_map;
    double_map_type m_stroke_map;

    double m_loop_rate;
    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> m_ddr;

    void offsetFRCB(double v);
    void offsetFLCB(double v);
    void offsetBRCB(double v);
    void offsetBLCB(double v);
};

#endif