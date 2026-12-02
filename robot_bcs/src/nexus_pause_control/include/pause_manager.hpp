#pragma once

#include <ros/ros.h>
#include "pause_caller.hpp"
#include "pause_action_interface.hpp"
#include <vector>
#include <string>

class PauseManager
{
    std::vector<std::shared_ptr<PauseActionInterface>> _pause_interfaces;
    std::shared_ptr<PauseCaller> _caller;
    ros::NodeHandle &_nh;

public:
    PauseManager(ros::NodeHandle &nh);
};