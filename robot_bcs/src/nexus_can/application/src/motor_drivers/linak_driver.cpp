#include "motor_drivers/motor_driver.h"

LINAKDriver::LINAKDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_map, const bool_map_type &polarity_map, const double_map_type &stroke_map, const string_key_map_type &linak_trajectory_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path)
    : MotorDriver(nh, pnh, loop_rate, master, eds_path), m_polarity_map(polarity_map), m_id_map(id_map), m_stroke_map(stroke_map), m_trajectory_map(linak_trajectory_map)
{
}

LINAKDriver::~LINAKDriver()
{
    heartbeat_thread_bool = false;
    if (heartbeat_send_thread.joinable())
        heartbeat_send_thread.join();
}

void LINAKDriver::runOutOrIn(uint8_t id, bool runOut)
{

    for (auto& node_pair : m_nodes) {
        
        if (node_pair.first == id)
        {
            if (isInGroupController(id))
            {
                m_trajectory_controller->setDisabled(true);
            }
            if (runOut) {
                std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->runOut();
            } else {
                std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->runIn();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            while (!(std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->isHomed()))
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
            }
            if (isInGroupController(id))
            {
                m_trajectory_controller->setDisabled(false);
            }
            break;
        }

    }
}

void LINAKDriver::runOut(const nexus_action_service_definition::runOutGoalConstPtr &goal)
{
    runOutOrIn(goal->id, true);
}

void LINAKDriver::runIn(const nexus_action_service_definition::runInGoalConstPtr &goal)
{
    runOutOrIn(goal->id, false);
}

void LINAKDriver::runAll(bool runOut)
{

    for (auto& node_pair : m_nodes) 
    {
        if (isInGroupController(node_pair.first))
        {
            if (m_trajectory_controller != nullptr)
                m_trajectory_controller->setDisabled(true);
        }

        std::string action = runOut ? "out" : "in";
        ROS_INFO("Running %s for %d", action.c_str(), (unsigned)node_pair.first);
        if (runOut)
            std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->runOut();
        else
            std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->runIn();

    }

    for (auto& node_pair : m_nodes) 
    {
        ROS_INFO_THROTTLE(1, "Waiting for %d to be homed", (unsigned)node_pair.first);
        while (!(std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->isHomed()))
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    for (auto& node_pair : m_nodes) 
    {
        if (isInGroupController(node_pair.first))
        {
            if (m_trajectory_controller != nullptr)
                m_trajectory_controller->setDisabled(false);
        }
    }
}

void LINAKDriver::runInAll()
{
    runAll(false);
}

void LINAKDriver::runOutAll()
{
    runAll(true);
}

void LINAKDriver::heartbeat_send_thread_function(const uint16_t consumer_heartbeat_time) const
{
    kaco::Message heartbeat_message = {0x745, false, 1, {0x05, 0, 0, 0, 0, 0, 0, 0}};
    ros::Rate r(8 / (0.001 * static_cast<double>(consumer_heartbeat_time)));

    while (ros::ok())
    {
        if (!heartbeat_thread_bool)
            return;
        m_master->core.send(heartbeat_message);
        r.sleep();
    }
}

void LINAKDriver::initializeAllNodes(bool height)
{
    for (auto &it : m_id_map)
    {
        if (checkHasID(it.first))
        {
            continue;
        }

        std::shared_ptr<LINAKNode> n;
        if (height)
        {
            n = std::make_shared<LINAKNode>(m_master->core, it.first, m_nh, m_pnh, m_loop_rate, m_polarity_map[it.first], m_stroke_map[it.first], height, "LINAK_HEIGHT");
        
        }
        else
        {
            n = std::make_shared<LINAKNode>(m_master->core, it.first, m_nh, m_pnh, m_loop_rate, m_polarity_map[it.first], m_stroke_map[it.first], height, "LINAK_STEERING");
        }
        
        {

            addNode(it.first, n);
            uint8_t node_id = it.first;
            m_software_error_threads[it.first] = std::thread([this, n, node_id]{
                n->waitForErrorState<MotorDriver>(*this, &MotorDriver::handleNodeSoftwareError, node_id);
            });
        }
    }
            
}

void LINAKDriver::initializeHeartBeatFunction()
{

    if (heartbeat_send_thread.joinable())
    {
        return;
    }

    const uint16_t heartbeat_time = 200;
    heartbeat_thread_bool = true;
    heartbeat_send_thread = std::thread(&LINAKDriver::heartbeat_send_thread_function, this, heartbeat_time);
}

void LINAKDriver::startDevices()
{   
    for (auto& node_pair : m_nodes) 
    {
        std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->start_device(m_eds_path, *this);
    }

    ROS_INFO_STREAM( "[LINAKDriver]: Started Devices");
    
    for (auto& node_pair : m_nodes) 
    {
        std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->setup_pdos();
    }

    ROS_INFO_STREAM("[LINAKDriver]: Setup PDOs");
}

bool LINAKDriver::initializeFromMap(const std::string &controller_type, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{

    bool height = false;
    if (controller_type == "LINAK_HEIGHT")
        height = true;
    else if (controller_type == "LINAK_STEERING")
        height = false;
    else
        throw std::logic_error("controller type invalid");

    initializeAllNodes(height);
    initializeHeartBeatFunction();
    startDevices();
    return true;
}

void LINAKDriver::initializeProfiles()
{
    boost::mutex::scoped_lock lock(m_node_mutex);
    for (auto& node_pair : m_nodes) 
    {
        std::dynamic_pointer_cast<LINAKNode>(node_pair.second)->bringUpProfile();
    }
}

bool LINAKDriver::isInGroupController(uint8_t node_id)
{
    string_key_map_type::const_iterator it = m_trajectory_map.begin();
    while (it != m_trajectory_map.end())
    {
        uint8_t tid = it->second;
        if (tid == node_id)
        {
            return true;
        }
        ++it;
    }
    return false;
}

void LINAKDriver::removeGroupController(uint8_t id)
{
    if (m_trajectory_map_initialized && isInGroupController(id))
    {

        ROS_INFO_STREAM("[LINAKDriver]: Removing Group Controller");
        m_trajectory_controller.reset();
        m_trajectory_map_initialized = false;
    }
}

bool LINAKDriver::disableNode(uint8_t id)
{

    std::dynamic_pointer_cast<LINAKNode>(m_nodes[id])->operationToggle(false);
    return true;
}

bool LINAKDriver::disableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    for (auto& node_pair : m_nodes) 
    {
        bool ret = disableNode(node_pair.first);

        if (!ret)
        {
            description += "[LINAKDriver]: Failed to Disable Node for ";
            description += std::to_string(node_pair.first);
            ROS_ERROR_STREAM("[LINAKDriver]: Failed to Disable Node for " << (unsigned)node_pair.first);
            technical_error_message = description;
            summary_error_message = "Sofware error occured when attempted to set a flag to false\n";
            recommended_action_message = "This is a bug, report to senior SW\n";
            return false;
        }
        
        ROS_INFO("[LINAKDriver]: Disabled Node %d", (unsigned)node_pair.first);
    
    }

    return true;
}
