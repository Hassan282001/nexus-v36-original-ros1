#include "controllers/linak_group_controller.h"
#include "ros_bridge/get_prefix.h"

FrameController::FrameController(ros::NodeHandle &nh, ros::NodeHandle &pnh, const string_key_map_type &trajectory_map)
    : LINAKGroupController(nh, pnh, trajectory_map)
{

    string_key_map_type::const_iterator it = m_trajectory_map.begin();
    while (it != m_trajectory_map.end())
    {
        std::string topic_prefix = getTopicPrefix(m_pnh, it->second);
        std::string differential_sub_topic = topic_prefix + "/differential_command";
        std::string absolute_sub_topic = topic_prefix + "/command";

        ros::Publisher differential_publisher = m_nh.advertise<std_msgs::Float64>(differential_sub_topic, 1);
        ros::Publisher absolute_publisher = m_nh.advertise<std_msgs::Float64>(absolute_sub_topic, 1);

        differential_publishers[it->second] = differential_publisher;
        absolute_publishers[it->second] = absolute_publisher;
        ++it;
    }

    differential_subscriber = m_nh.subscribe("frame_differential/command", 1, &FrameController::differential_callback, this);
    absolute_subscriber = m_nh.subscribe("frame_absolute/command", 1, &FrameController::absolute_callback, this);
}

FrameController::~FrameController() {}

void FrameController::differential_callback(const std_msgs::Float64 &msg)
{
    for (const auto &pub : differential_publishers)
    {
        std_msgs::Float64 pubmsg;
        pubmsg.data = msg.data;
        pub.second.publish(pubmsg);
    }
}

void FrameController::absolute_callback(const std_msgs::Float64 &msg)
{
    for (const auto &pub : absolute_publishers)
    {
        std_msgs::Float64 pubmsg;
        pubmsg.data = msg.data;
        pub.second.publish(pubmsg);
    }
}
