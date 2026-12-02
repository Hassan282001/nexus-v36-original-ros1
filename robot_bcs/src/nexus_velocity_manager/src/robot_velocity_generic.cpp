#include "../include/velocity_caller.hpp"
#include "../include/velocity_action_interface.hpp"
#include "../include/velocity_manager.hpp"
#include <vector>
#include <string>

VelocityCaller::VelocityCaller(ros::NodeHandle nh)
{
    this->_ac = std::make_shared<actionlib::SimpleActionClient<nexus_velocity_manager::VelocityAction>>(nh, "velocity_robot_action");
    this->_ac->waitForServer();
}

bool VelocityCaller::add_velocity_client(std::string id)
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    if (deccelerate_request.find(id) == deccelerate_request.end())
    {
        deccelerate_request[id] = false;
        return true;
    }
    return false;
}

void VelocityCaller::remove_velocity_client(std::string id)
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    deccelerate_request.erase(id);
}

void VelocityCaller::set_velocity_state(std::string id, bool state)
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    deccelerate_request[id] = state;
}

void VelocityCaller::print_velocity_state()
{
    ROS_INFO("[VelocityCaller]: Velocity State: ");
    for (const auto &req : deccelerate_request)
    {
        ROS_INFO_STREAM(req.first << ' ' << std::boolalpha << req.second);
    }
    ROS_INFO("\n");
}

void VelocityCaller::deccelerate_robot(bool deccelerate)
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    nexus_velocity_manager::VelocityGoal goal;
    goal.deccelerate = deccelerate;
    _ac->sendGoal(goal);

    _ac->waitForResult();
}

bool VelocityCaller::is_slow() // true -> no need to deccelerate, false - > need to deccelerate
{
    std::lock_guard<std::mutex> scoped_lock(mx);
    for (const auto &req : deccelerate_request)
    {
        if (req.second)
        {
            return false;
        }
    }
    return true;
}

void VelocityActionInterface::start_action_server()
{
    _as->start();
}

VelocityActionInterface::VelocityActionInterface(std::shared_ptr<VelocityCaller> caller, std::string id, ros::NodeHandle &nh) : _p_caller(caller), _id(id), _nh(nh)
{
    if (_p_caller->add_velocity_client(id))
    {
        _as = std::make_shared<actionlib::SimpleActionServer<nexus_velocity_manager::VelocityAction>>(_nh, "velocity_robot_interface_" + id, boost::bind(&VelocityActionInterface::action_cb, this, _1), false);

        ROS_INFO("[VelocityActionInterface]: Adding velocity interface");
    }
    else
    {
        ROS_ERROR("[VelocityActionInterface]: Attempted to add a velocity client with an already existing ID!");
    }
}

void VelocityActionInterface::set_action_result(bool result)
{
    nexus_velocity_manager::VelocityResult res;
    res.deccelerated = result;
    _as->setSucceeded(res);
}

void VelocityActionInterface::action_cb(const nexus_velocity_manager::VelocityGoalConstPtr &goal)
{
    ROS_INFO_STREAM("[VelocityActionInterface::action_cb]: " << _id);

    if (goal->deccelerate)
    {
        _p_caller->set_velocity_state(_id, true);
        _p_caller->deccelerate_robot(true);
        _p_caller->print_velocity_state();

        set_action_result(true);
        return;
    }
    _p_caller->set_velocity_state(_id, false);

    if (_p_caller->is_slow())
    {
        _p_caller->deccelerate_robot(false);
        _p_caller->print_velocity_state();

        set_action_result(false);
        return;
    }
    _p_caller->print_velocity_state();
    set_action_result(true);
    return;
}

VelocityManager::VelocityManager(ros::NodeHandle &nh) : _nh(nh)
{
    _caller = std::make_shared<VelocityCaller>(_nh);
    std::vector<std::string> clients;
    bool success = nh.getParam("/nexus/velocity_clients", clients);
    std::string clients_string = "";

    ROS_INFO_STREAM("[VelocityManager]: clients size : " << clients.size());
    for (auto &client : clients)
    {
        clients_string += client + " ";
    }

    ROS_INFO_STREAM("[VelocityManager]: Connecting clients [" << clients_string << "]");
    for (auto client : clients)
    {
        _velocity_interfaces.push_back(std::make_shared<VelocityActionInterface>(_caller, client, _nh));
    }

    for (auto &i : _velocity_interfaces)
    {
        i->start_action_server();
    }
    ROS_INFO("[VelocityManager]: VelocityManager Initialized");
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "robot_velocity_interface");
    ros::NodeHandle nh;
    VelocityManager VelocityManager(nh);
    ros::spin();
    return 0;
}