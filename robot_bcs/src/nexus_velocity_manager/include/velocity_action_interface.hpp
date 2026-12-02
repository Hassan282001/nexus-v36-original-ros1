#pragma once

#include "velocity_caller.hpp"
#include <actionlib/server/simple_action_server.h>

class VelocityActionInterface
{
    std::shared_ptr<VelocityCaller> _p_caller;
    std::string _id;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_velocity_manager::VelocityAction>> _as;

public:
    VelocityActionInterface(std::shared_ptr<VelocityCaller> caller, std::string id, ros::NodeHandle &nh);
    void start_action_server();

private:
    ros::NodeHandle &_nh;
    void action_cb(const nexus_velocity_manager::VelocityGoalConstPtr &goal);
    void set_action_result(bool result);
};