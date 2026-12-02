#pragma once

#include <map>
#include <mutex>
#include <actionlib/client/simple_action_client.h>
#include <nexus_velocity_manager/VelocityAction.h>

class VelocityCaller
{
    std::map<std::string, bool> deccelerate_request;
    std::shared_ptr<actionlib::SimpleActionClient<nexus_velocity_manager::VelocityAction>> _ac;
    std::mutex mx;

public:
    VelocityCaller(ros::NodeHandle nh);
    bool add_velocity_client(std::string id);
    void remove_velocity_client(std::string id);
    void set_velocity_state(std::string id, bool state);
    void deccelerate_robot(bool deccelerate);
    bool is_slow();
    void print_velocity_state();
};
