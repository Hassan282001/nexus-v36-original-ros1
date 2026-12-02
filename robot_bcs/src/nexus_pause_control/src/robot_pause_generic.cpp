#include "../include/pause_caller.hpp"
#include "../include/pause_action_interface.hpp"
#include "../include/pause_manager.hpp"
#include <vector>
#include <string>
#include <std_msgs/String.h>

PauseCaller::PauseCaller(ros::NodeHandle nh)
{

    // TODO change from string to bool publisher
    this->pause_state_string_publisher = nh.advertise<std_msgs::String>("pause_caller_status", 1, true);
    this->_ac = std::make_shared<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>>(nh, "pause_robot_action");
    this->_ac->waitForServer();
}

// TODO mutex the pause caller
bool PauseCaller::add_pause_client(std::string id)
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    if (pause_request.find(id) == pause_request.end())
    {
        pause_request[id] = false;
        return true;
    }
    return false;
}

void PauseCaller::remove_pause_client(std::string id)
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    pause_request.erase(id);
}

void PauseCaller::set_pause_state(std::string id, bool state)
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    pause_request[id] = state;
}

void PauseCaller::print_pause_state()
{
    for (const auto &kw : pause_request)
    {
        ROS_INFO_STREAM(kw.first << ' ' << std::boolalpha << kw.second);
    }
    ROS_INFO("\n");
}

void PauseCaller::publish_pause_string(bool a)
{
    std_msgs::String msg;
    msg.data = a ? "Running" : "Paused";
    this->pause_state_string_publisher.publish(msg);
}

void PauseCaller::pause_robot(bool pause)
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    nexus_pause_control::PauseGoal goal;
    goal.pause = pause;
    _ac->sendGoal(goal);

    // TODO : validate this bits of code
    // Blocking the thread may not be ideal ?
    // waitForResult is blocking the thread
    // so we may want to have ros spin to consume any
    // active subscription

    _ac->waitForResult();
    // while( _ac -> waitForResult(ros::Duration(0.1)))
    //{
    //   ros::spinOnce();
    // }
}

bool PauseCaller::is_pause() // true -> no need to pause, false - > need to pause
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    for (const auto &kw : pause_request)
    {
        if (kw.second)
        {
            return false;
        }
    }
    return true;
}

PauseActionInterface::PauseActionInterface(std::shared_ptr<PauseCaller> caller, std::string id, ros::NodeHandle &nh) : _p_caller(caller), _id(id), _nh(nh)
{
    if (_p_caller->add_pause_client(id))
    {
        _as = std::make_shared<actionlib::SimpleActionServer<nexus_pause_control::PauseAction>>(_nh, "pause_robot_interface_" + id, boost::bind(&PauseActionInterface::action_cb, this, _1), false);

        ROS_INFO("Adding pause interface");
    }
    else
    {
        ROS_ERROR("Attempted to add a pause client with an already existing ID!");
    }
}

void PauseActionInterface::start_action_server()
{
    _as->start();
}

void PauseActionInterface::action_cb(const nexus_pause_control::PauseGoalConstPtr &goal)
{
    ROS_INFO_STREAM("PAUSE ACTION_CB : " << _id);

    if (goal->pause)
    {
        _p_caller->set_pause_state(_id, true);
        _p_caller->pause_robot(true);
        _p_caller->print_pause_state();
        _p_caller->publish_pause_string(_p_caller->is_pause());

        set_action_result(true);
        return;
    }
    _p_caller->set_pause_state(_id, false);

    if (_p_caller->is_pause())
    {
        _p_caller->pause_robot(false);
        _p_caller->print_pause_state();
        _p_caller->publish_pause_string(_p_caller->is_pause());

        set_action_result(false);
        return;
    }
    _p_caller->print_pause_state();
    _p_caller->publish_pause_string(_p_caller->is_pause());

    set_action_result(true);
    return;
}

void PauseActionInterface::set_action_result(bool result)
{
    nexus_pause_control::PauseResult res;
    res.paused = result;
    _as->setSucceeded(res);
}

PauseManager::PauseManager(ros::NodeHandle &nh) : _nh(nh)
{
    _caller = std::make_shared<PauseCaller>(_nh);
    // array ???
    //_nh.getParam("/nexus/pause_clients",_pause_interfaces, std::vector<std::string>());
    std::vector<std::string> clients;
    bool success = _nh.getParam("/nexus/pause_clients", clients);
    std::string clients_string = "";

    ROS_INFO_STREAM("clients size : " << clients.size());
    for (auto &client : clients)
    {
        clients_string += client + " ";
    }

    ROS_INFO_STREAM("Connecting clients [" << clients_string << "]");
    for (auto i : clients)
    {
        _pause_interfaces.push_back(std::make_shared<PauseActionInterface>(_caller, i, _nh));
    }

    for (auto &i : _pause_interfaces)
    {
        i->start_action_server();
    }
    ROS_INFO("PauseManager Initialized");
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "robot_pause_interface");
    ros::NodeHandle nh;
    PauseManager PauseManager(nh);
    ros::spin();
    return 0;
}