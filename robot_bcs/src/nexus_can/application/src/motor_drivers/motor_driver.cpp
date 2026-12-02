#include "motor_drivers/motor_driver.h"

MotorDriver::MotorDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path)
    : m_master(master), m_loop_rate(loop_rate), m_nh(nh), m_pnh(pnh), m_eds_path(eds_path)
{
    m_software_error_client = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::softwareErrorAction>>("software_error_action", true);
}

MotorDriver::~MotorDriver()
{

    for (auto& node_pair : m_nodes) 
    {
        removeNode(node_pair.first);
    }

    m_nodes.clear();
    m_master->stop();
}

void MotorDriver::removeSoftwareErrorThread(uint8_t id)
{
    if (!checkHasID(id))
    {
        ROS_FATAL_STREAM("[MotorDriver::removeSoftwareErrorThread]: does not have ID " << (unsigned)id);
    }
    else
    {
       
        if (m_software_error_threads.find(id) != m_software_error_threads.end())
        {
                
            m_nodes[id]->setSoftwareErrorReturn(true);
            if (m_software_error_threads[id].joinable()) m_software_error_threads[id].join();
            m_software_error_threads.erase(id);
        }
        
    }
}

void MotorDriver::resetDeleteNodeThread(uint8_t id)
{
    if (m_node_delete_node_thread.find(id) != m_node_delete_node_thread.end())
    {

        m_node_delete_node_bool[id] = true;
        {
            std::unique_lock<std::mutex> dlock(*(m_delete_mtx[id]));
            m_delete_cv[id]->notify_one();
        }

        if (m_node_delete_node_thread[id].joinable()) 
        {
            m_node_delete_node_thread[id].join();
        }

        m_node_delete_node_thread.erase(id);

        m_node_delete_node_bool.erase(id);
        m_delete_mtx.erase(id);
        m_delete_cv.erase(id);

    }
    
}
void MotorDriver::removeDeleteNodeThread(uint8_t id)
{
    if (!checkHasID(id))
    {
        ROS_FATAL_STREAM("[MotorDriver::removeDeleteNodeThread]: does not have ID " << (unsigned)id);
    }
    else
    {

        resetDeleteNodeThread(id);

    }
}

bool MotorDriver::setObject(const std::string &key, uint8_t id, double &v)
{

    if (checkHasID(id)) {
        try{
            return m_nodes[id]->setObject(key, v);
        }
        catch (...)
        {
            ROS_ERROR_STREAM("Exception setting object: " << key << " for node " << static_cast<unsigned>(id));
            return false;
        }
    }
    else
    {
        ROS_ERROR_STREAM("No node found with ID: " << static_cast<unsigned>(id));
        return false;
    }
}

bool MotorDriver::getObject(uint8_t id, const std::string& key, double& v) { 
    
    if (checkHasID(id)) {
        return m_nodes[id]->getObject(key, v);
    } else {
        ROS_WARN_STREAM("No node found with ID: " << static_cast<unsigned>(id));
        return false; // Return an empty Value object in case the node is not found
    }
}

std::shared_ptr<kaco::Device> MotorDriver::getDevice(uint8_t id){   
    if (checkHasID(id))
    {
        return m_nodes[id]->getDevice();
    }
    return nullptr;
}

bool MotorDriver::saveObject(uint8_t nodeid)
{

    if (!checkValid(nodeid))
    {
        ROS_WARN("Node node %u does not exist", nodeid);
        return false;
    }
    
    try
    {
        ROS_INFO("Saving Object Dictionary to Non-Volatile Memory");
        double v = 0x65766173;
        m_nodes[nodeid]->setObject("Store_parameter_field/save_all_parameters", v);
    }catch(...)
    {
        ROS_FATAL("Exception when setting object");
        return false;
    }
    
    return true;
}


bool MotorDriver::checkHasID(uint8_t id) {
    return (m_nodes.find(id) != m_nodes.end());
}

bool MotorDriver::checkValid(uint8_t id)
{
    if (checkHasID(id))
    {
        if (m_nodes[id] == nullptr) return false;
        else return true;
    }
    else
    {
        return false;
    }
}

void MotorDriver::addNode(uint8_t id, std::shared_ptr<MotorNode> node)
{
    if (checkHasID(id))
    {
        ROS_FATAL_STREAM("Trying to add existing node " << (unsigned)id);
        return;
    } 

    boost::mutex::scoped_lock lock(m_node_mutex);
    m_nodes[id] = node;
    
    resetDeleteNodeThread(id);

    m_nodes_to_delete[id] = false;
    
    m_delete_mtx[id] = std::make_shared<std::mutex>();
    m_delete_cv[id] = std::make_shared<std::condition_variable>();

    m_node_delete_node_bool[id] = false;
    m_node_delete_node_thread[id] = std::thread(&MotorDriver::nodeNodeDeleteMonitor, this, id);

}

void MotorDriver::removeNode(uint8_t id)
{
    if (!checkHasID(id)) 
    {
        ROS_FATAL_STREAM("Trying to remove non-existing node " << (unsigned)id);
        return;
    } 

    boost::mutex::scoped_lock lock(m_node_mutex);
    removeGroupController(id);
    m_nodes[id]->bringDownProfile();
    removeDeleteNodeThread(id);
    removeSoftwareErrorThread(id);
    
    m_nodes.erase(id);
    
    if (!m_nodes.size()) m_called_sw_error = false;

}

void MotorDriver::handleNodeSoftwareError(const nexus_action_service_definition::errorReport& error_report, uint8_t id)
{
    std::lock_guard<std::mutex> lock(m_handle_software_error_mutex);

    if (!m_called_sw_error)
    {
        if(!m_software_error_client->isServerConnected())
        {
            ROS_ERROR("[MotorDriver]: Software error client not connected!");
        }
        else
        {

            ROS_ERROR("[MotorDriver]: Node %d calling sofware error action!", (unsigned)id);
            nexus_action_service_definition::softwareErrorGoal g;
            g.error_report = error_report;
            m_software_error_client->sendGoal(g);    
            m_called_sw_error = true;

        }
        
    }
    
    m_nodes_to_delete[id] = true;
    {
        std::unique_lock<std::mutex> dlock(*(m_delete_mtx[id]));
        m_delete_cv[id]->notify_one();
    }
    
}

void MotorDriver::nodeNodeDeleteMonitor(uint8_t id)
{
    while (true) {  

        std::unique_lock<std::mutex> dlock(*(m_delete_mtx[id]));

        m_delete_cv[id]->wait(dlock, [this, id] {
            return (m_nodes_to_delete[id] == true) || (m_node_delete_node_bool[id] == true);
        });
        
        if (m_node_delete_node_bool[id]) return;

        if (m_nodes_to_delete[id])
        {

            boost::mutex::scoped_lock lock(m_node_mutex);
            removeGroupController(id);
            removeSoftwareErrorThread(id);
            m_nodes[id]->bringDownProfile();
            m_nodes.erase(id);
            if (!m_nodes.size()) m_called_sw_error = false;

            return;
        }
    }
}

void MotorDriver::killNode(uint8_t id)
{
    bool has = checkHasID(id);

    if (!has)
    {
        ROS_WARN_STREAM("Requested Killing node " << (unsigned)id << " but it does not exist");
        return;
    }
    
    removeNode(id);

}

void MotorDriver::killNodes() {
    for (const auto& node_pair : m_nodes) {
        killNode(node_pair.first);
    }
}

void MotorDriver::haltNode(uint8_t id, bool h)
{
    bool has = checkHasID(id);

    if (!has)
    {
        ROS_WARN_STREAM("Requested Halthing node " << (unsigned)id << " but it does not exist");
        return;
    }

    std::shared_ptr<MotorNode> node = m_nodes[id];
    if (node != nullptr)
    {
        node->haltDevice(h);
    }
}

void MotorDriver::haltNodes(bool h)
{

    for (const auto& node_pair : m_nodes) 
    {
        haltNode(node_pair.first, h);
    }
}
