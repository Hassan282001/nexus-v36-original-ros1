#pragma once

#include <map>
#include "nexus_pause_control/PauseAction.h"
#include <actionlib/client/simple_action_client.h>
#include <mutex>

class PauseCaller
{
    std::map<std::string, bool> pause_request;
    std::shared_ptr<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>> _ac;
    ros::Publisher pause_state_string_publisher;
    std::mutex mx;

public:
    PauseCaller(ros::NodeHandle nh);
    bool add_pause_client(std::string id);
    void remove_pause_client(std::string id);
    void set_pause_state(std::string id, bool state);
    void publish_pause_string(bool);
    void pause_robot(bool pause);
    bool is_pause();
    void print_pause_state();
};