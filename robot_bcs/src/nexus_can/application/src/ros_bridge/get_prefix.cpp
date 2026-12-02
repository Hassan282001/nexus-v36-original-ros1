#include "ros_bridge/get_prefix.h"

bool getDeltaPrefix(const ros::NodeHandle &nh, std::string frame_name, std::string &prefix, std::string keyname)
{
    std::map<std::string, std::string> delta_topic_prefix_map;
    nh.getParam(keyname, delta_topic_prefix_map);

    std::map<std::string, std::string>::iterator nwit = delta_topic_prefix_map.begin();

    if (!delta_topic_prefix_map.size())
    {
        ROS_ERROR("[ERROR]! delta_topic_prefix_map not provided on param server");
        return false;
    }
    else
    {
        std::map<std::string, std::string>::const_iterator it = delta_topic_prefix_map.find(frame_name);
        if (it == delta_topic_prefix_map.end())
        {
            ROS_ERROR("[ERROR]! Invalid frame name given to lookup prefix, %s", frame_name.c_str());
            return false;
        }

        prefix = delta_topic_prefix_map[frame_name];
        return true;
    }
}

std::string getTopicPrefix(const ros::NodeHandle &nh, uint8_t node_id)
{
    std::map<std::string, std::string> node_to_wheel_map;
    nh.getParam("node_to_wheel", node_to_wheel_map);

    std::map<std::string, std::string>::iterator nwit = node_to_wheel_map.begin();

    if (!node_to_wheel_map.size())
        ROS_FATAL("[ERROR]! node_to_wheel not provided on param server");

    while (nwit != node_to_wheel_map.end())
    {
        uint8_t id = uint8_t(std::stoi((*nwit).first));
        if (id == node_id)
        {
            return nwit->second;
        }
        ++nwit;
    }

    return "node_" + std::to_string(node_id);
}