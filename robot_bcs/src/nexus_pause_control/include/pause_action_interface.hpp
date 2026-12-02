#pragma once

#include "nexus_pause_control/PauseGoal.h"
#include "pause_caller.hpp"
#include <actionlib/server/simple_action_server.h>
#include "nexus_pause_control/PauseAction.h"

class PauseActionInterface
{
    std::shared_ptr<PauseCaller> _p_caller;
    std::string _id;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_pause_control::PauseAction>> _as;

public:
    PauseActionInterface(std::shared_ptr<PauseCaller> caller, std::string id, ros::NodeHandle &nh);
    void start_action_server();

private:
    ros::NodeHandle &_nh;
    void action_cb(const nexus_pause_control::PauseGoalConstPtr &goal);
    void set_action_result(bool result);
};