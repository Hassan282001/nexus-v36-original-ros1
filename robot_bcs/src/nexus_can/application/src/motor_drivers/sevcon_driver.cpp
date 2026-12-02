#include <motor_drivers/motor_driver.h>

SEVCONDriver::SEVCONDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_modes, const int_map_type &gear_map, const bool_map_type &polarity_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path)
    : DS402Driver(nh, pnh, id_modes, gear_map, polarity_map, loop_rate, master, eds_path)
{
    m_contactor_service = nh.serviceClient<nexus_action_service_definition::contactorEngage>("engage_contactor");
    bool ret = m_contactor_service.waitForExistence(ros::Duration(2));

    if (!ret)
    {
        ROS_FATAL("[SEVCONDriver]: Could not find 'engage_contactor' service!");
    }
}

SEVCONDriver::~SEVCONDriver()
{
}

bool SEVCONDriver::closeContactor()
{
    if (!m_contactor_service.exists())
    {
        ROS_FATAL("Contactor service not available!");
        return false;
    }

    nexus_action_service_definition::contactorEngage::Request rqt;
    nexus_action_service_definition::contactorEngage::Response resp;

    m_contactor_service.call(rqt, resp);
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    return true;
}

bool SEVCONDriver::setupBus(uint8_t id, std::string &description)
{

    std::shared_ptr<SEVCONNode> node_to_start = std::dynamic_pointer_cast<SEVCONNode> (m_nodes[id]);
    assert (node_to_start != nullptr);

    try
    {
        /* code */
        node_to_start->disengageBrake();
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        description += "/Exception while setting up bus for node ";
        description += std::to_string(id);
        description += " ";
        description += e.what();
        description += "/";
        return false;
    }

    return true;
}

bool SEVCONDriver::preCharge(uint8_t id)
{

    std::shared_ptr<SEVCONNode> node_to_start = std::dynamic_pointer_cast<SEVCONNode>(m_nodes[id]);
    assert (node_to_start != nullptr);

    std::shared_ptr<kaco::Device> dev = node_to_start->getDevice();
    const kaco::Value &minimum_precharge_level = dev->get_entry("Minimum_precharge_level"); // 0x5821

    dev->set_entry("Capacitor Precharge activate", uint8_t(0x01), kaco::WriteAccessMethod::sdo);

    std::chrono::time_point<std::chrono::high_resolution_clock> start = std::chrono::high_resolution_clock::now();
    while (true)
    {
        const kaco::Value &capacitor_voltage = dev->get_entry("Capacitor Voltage");

        std::chrono::time_point<std::chrono::high_resolution_clock> end = std::chrono::high_resolution_clock::now();
        double elapsed = static_cast<double>(std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count()) * 0.001;

        if ((double(uint32_t(capacitor_voltage)) * 0.0625) >= (double(uint16_t(minimum_precharge_level)) * 0.0625))
        {
            ROS_INFO_STREAM("[SEVCONDriver]: Precharge time for node " << (unsigned)id << " : " << elapsed);
            break;
        }

        if (elapsed > 5)
        {
            return false;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    return true;
}

void SEVCONDriver::preChargeThread(uint8_t id, std::promise<bool> &&p)
{
    p.set_value(preCharge(id));
}

bool SEVCONDriver::enableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{

    for (auto & node_pair : m_nodes)
    {
        if (!(std::dynamic_pointer_cast<SEVCONNode>(node_pair.second)->hasStarted()))
        {
            ROS_ERROR_STREAM("Node " << (unsigned)node_pair.first << " has not been started, so it cannot be enabled");
            description += "Node ";
            description += (unsigned)node_pair.first;
            description += " has not been started, so it cannot be enabled";
            technical_error_message = description;
            summary_error_message = "This situation should never happen and is a software error\n";
            recommended_action_message = "Notify SW Senior Eng\n";
            return false;
        }
    }

    m_precharge_threads.clear();
    
    std::map<uint8_t, std::future<bool>> futures;
    std::map<uint8_t, std::promise<bool>> promises;
    
    for (const auto & node_pair : m_nodes)
    {
        std::promise<bool> success;
        promises[node_pair.first] = std::move(success);

        std::future<bool> f = promises[node_pair.first].get_future();
        futures[node_pair.first] = std::move(f);
    }
    
    for (const auto & node_pair : m_nodes)
    {
        m_precharge_threads[node_pair.first] = std::make_shared<std::thread>(&SEVCONDriver::preChargeThread, this, node_pair.first, std::move(promises[node_pair.first]));
    }
    
    for (const auto & node_pair : m_nodes)
    {
        if (m_precharge_threads[node_pair.first]) m_precharge_threads[node_pair.first]->join();
    }

    for (const auto & node_pair : m_nodes)
    {
        if (!(futures[node_pair.first].get()))
        {
            description += "/Failed to precharge for node ";
            description += std::to_string(node_pair.first);
            description += "/";
            technical_error_message = description;
            summary_error_message = "The SEVCON in question is compromised, and the hardware needs to be inspected physically\n";
            recommended_action_message = "Try restarting the stack, if the same error happens, or an error happens before the enable stage. Notify HW Senior Eng\n";
            return false;
        }
    }


    if (!closeContactor())
    {
        description += "/Failed to close contactor/";
        technical_error_message = description;
        summary_error_message = "This suggests that the close contactor server is not available. This should not happen if the PLC program is up.\n";
        recommended_action_message = "Try restarting the stack, if the same error happens, it is a software bug, notify senior SW\n";
        return false;
    }
    
    for (const auto & node_pair : m_nodes)
    {
        if (!setupBus(node_pair.first, description))
        {
            technical_error_message = description;
            summary_error_message = "Attempting to disengage the brake of the sevcon failed, because writing to the device seems to have failed.\n";
            recommended_action_message = "Try restarting the stack, if the same error happens, it is a software bug, notify senior SW\n";
            return false;
        }
    }
    

    
    for (auto & node_pair : m_nodes)
    {
   
        haltNode(node_pair.first, false);
        
        if (!enableNode(node_pair.first, description))
        {
            
            std::dynamic_pointer_cast<SEVCONNode>(node_pair.second)->operationEnableFailHandle(description);
            technical_error_message = description;
            summary_error_message = "Going to operation enabled failed. This usually means the power to the motors is not being forwarded correctly, OR, another error happened while this process was taking place, which interrupted the process.\n";
            recommended_action_message = "Try restarting the stack, if the same error happens, notify senior HW eng\n";
            return false;
        }

        ROS_INFO("[SEVCONDriver]: Enabled Node %d", (unsigned)node_pair.first);
    
    }

    return true;
}

bool SEVCONDriver::isTrajectoryStop(uint8_t id)
{

    if (!checkHasID(id))
    {
        ROS_WARN_STREAM("[SEVCONDriver::isTrajectoryStop]: Does not have ID " << (unsigned)id);
        return true;
    }

    std::shared_ptr<SEVCONNode> node = std::dynamic_pointer_cast<SEVCONNode> (m_nodes[id]);
    double v;
    node->getVelocity(v);
    return (fabs(v) < 0.02);
}

bool SEVCONDriver::bringupControllers(std::string &error_message)
{
    initializeProfiles();
    return true;
}

void SEVCONDriver::initializeProfiles()
{
    for (auto & node_pair : m_nodes)
    {
        std::shared_ptr<SEVCONNode> n = std::dynamic_pointer_cast<SEVCONNode>(node_pair.second);
        n->bringUpProfile();
    }
}
