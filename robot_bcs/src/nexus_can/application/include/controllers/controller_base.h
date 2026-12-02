#ifndef CONTROLLER_BASE_H_
#define CONTROLLER_BASE_H_

#include <unordered_map>
#include <ros/ros.h>
#include "trajectory_interface.h"
#include "collision_avoidance.h"

#include "core.h"
#include "canopen/status_word_handler.h"
#include "motion_profiles/motion_profiles.h"
#include "message.h"
#include "vec_types/vec.h"
#include "enDat21_encoder.h"

#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>

#include <geometry_msgs/Point.h>
#include <actionlib/server/simple_action_server.h>
#include <nexus_action_service_definition/TrajectoryAction.h>
#include <nexus_action_service_definition/GripperAction.h>
#include <nexus_action_service_definition/BlowAction.h>

#include "codian_manager.h"
#include <tf/transform_broadcaster.h>
#include "ros_bridge/get_prefix.h"
#include "abort_conditions.h"
#include <geometry_msgs/PointStamped.h>
#include <actionlib/client/simple_action_client.h>
#include "processing_order.h"

typedef std::unordered_map<uint8_t, std::shared_ptr<StatusWordHandler>> t_status_word_map;
typedef std::unordered_map<uint8_t, std::shared_ptr<InterpolatedPosition>> t_interpolated_profile_map;

class ControllerBase
{
public:
    ControllerBase(ros::NodeHandle &, ros::NodeHandle &);
    virtual ~ControllerBase();

    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;
};

#endif
