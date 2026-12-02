#pragma once

#include <ros/ros.h>
#include "velocity_caller.hpp"
#include "velocity_action_interface.hpp"
#include <vector>
#include <string>

class VelocityManager
{
    std::vector<std::shared_ptr<VelocityActionInterface>> _velocity_interfaces;
    std::shared_ptr<VelocityCaller> _caller;
    ros::NodeHandle &_nh;

public:
    VelocityManager(ros::NodeHandle &nh);
};