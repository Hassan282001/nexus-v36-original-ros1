#ifndef GET_PREFIX_H_
#define GET_PREFIX_H_
#include <ros/ros.h>

bool getDeltaPrefix(const ros::NodeHandle &nh, std::string frame_name, std::string &, std::string);
std::string getTopicPrefix(const ros::NodeHandle &nh, uint8_t node_id);

#endif