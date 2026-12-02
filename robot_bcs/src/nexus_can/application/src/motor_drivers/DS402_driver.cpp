#include "motor_drivers/motor_driver.h"

DS402Driver::DS402Driver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_modes, const int_map_type &gear_map, const bool_map_type &polarity_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path)
    : MotorDriver(nh, pnh, loop_rate, master, eds_path), m_id_modes(id_modes), m_gear_map(gear_map), m_polarity_map(polarity_map)
{
}

DS402Driver::~DS402Driver()
{
}

bool DS402Driver::enableNode(uint8_t id, std::string &description)
{

    std::shared_ptr<DS402Node> node_to_enable = std::dynamic_pointer_cast<DS402Node>(m_nodes[id]);
    State402::InternalState prev_state = node_to_enable->getState();

    assert(node_to_enable != nullptr);
    if (!node_to_enable->operation_enable())
    {
        ROS_FATAL_STREAM("[DS402Driver]: Failed switching states to operation enable " << node_to_enable->get_id());
        description += "/Failed to enter operation enabled: Node: ";
        description += std::to_string(node_to_enable->get_id());
        description += "/";
        return false;
    }

    return true;
}

bool DS402Driver::disableNode(uint8_t id, std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    std::shared_ptr<DS402Node> node_to_disable = std::dynamic_pointer_cast<DS402Node>(m_nodes[id]);

    assert(node_to_disable != nullptr);
    if (!node_to_disable->operation_disable())
    {
        ROS_FATAL_STREAM("[DS402Driver]: Failed switching states to switch on disabled " << (unsigned)id );
        description += "/Failed to enter switch on disabled/";
        return false;
    }

    return true;
}

bool DS402Driver::disableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{

    std::vector<std::future<bool>> futures;

    for (auto& node_pair : m_nodes) {
        // Use std::async to run each disableNode call in a separate thread
        futures.push_back(std::async(std::launch::async, &DS402Driver::disableNode, this, node_pair.first, std::ref(description), std::ref(technical_error_message), std::ref(summary_error_message), std::ref(recommended_action_message)));
    }

    bool all_nodes_disabled = true;

    // Wait for all threads to complete and check the results
    for (auto& future : futures) {
        bool ret = future.get();
        if (!ret) {
            all_nodes_disabled = false;
        }
    }

    return all_nodes_disabled;
    
}

bool DS402Driver::startNode(uint8_t id, std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{

    std::shared_ptr<DS402Node> node_to_start = std::dynamic_pointer_cast<DS402Node>(m_nodes[id]);
    assert (node_to_start != nullptr);

    if (node_to_start->hasStarted())
    {
        return true;
    }

    try
    {
        if (!node_to_start->start_device(m_eds_path, description))
        {
            technical_error_message = description;
          
            summary_error_message = "A communication error occured when trying to configure the device, OR, the Driver never received the first heartbeats for the device with id " + std::to_string(node_to_start->get_id()) + ", which is a " + node_to_start->m_node_type + "\n";
            
            std::string recommended_action_message;

            recommended_action_message = "**Operations**\n";
            recommended_action_message += "1. Restart the stack. If same issue happens again, notify Engineering\n";
            recommended_action_message += "**Engineering**\n\n";
            recommended_action_message += "If the device mentioned above is a SEVCON, and the error is related to an exception, or setting up PDOs, in the past the device hardware is compromised. The OPS person should inspect water damage, or any physical damage on the device. If no damage is found, the controller may be dead anyways, esaclate to sensior ENG\n";
            recommended_action_message += "If the error is related to setting up the hearbeat consumer for node, this means that we were able to communicate with the device, but it never sent any heartbeats after being configured. This is unusual and never has happened before, escalate to senior ENG\n";
            
            recommended_action_message += "If the device mentioned above is a AMC, we want to power cycle with the key switch.\n";
            recommended_action_message += "If after the switch power cycle, same error occures, escalate to senior Eng\n";
            return false;
        }
            
    }
    catch (...)
    {
        ROS_FATAL_STREAM("[DS402Driver]: FAILED: Started Device" << (unsigned)node_to_start->get_id());
        description += "/Exception while starting device for node ";
        description += std::to_string(node_to_start->get_id());
        description += "/";

        technical_error_message = description;

        summary_error_message = "A software error occured while trying to initialize node ";
        summary_error_message += std::to_string(node_to_start->get_id());
        summary_error_message += " which is of node type ";
        summary_error_message += node_to_start->m_node_type;
        summary_error_message += "\n";

        recommended_action_message = "**Operations**\n";
        recommended_action_message += "1. If the node type above is SEVCON, Restart the stack. If same issue happens again, notify Engineering\n";
        recommended_action_message += "2. If the node type above is AMC, Restart the robot with the key switch. If same issue happens again, notify Engineering\n";
        recommended_action_message += "**Engineering**\n";
        recommended_action_message += "Escalate to senior Eng.\n";

        return false;
    }

    try
    {
        node_to_start->setup_pdos();
    }
    catch (...)
    {
        ROS_FATAL_STREAM("[DS402Driver]: FAILED: Setup PDOs for Device " << (unsigned)node_to_start->get_id());
        description += "/Exception while seting up PDOs for device for node ";
        description += std::to_string(node_to_start->get_id());
        description += "/";

        technical_error_message = description;

        summary_error_message = "A software error occured while trying to initialize node ";
        summary_error_message += std::to_string(node_to_start->get_id());
        summary_error_message += " which is of node type ";
        summary_error_message += node_to_start->m_node_type;
        summary_error_message += "\n";

        recommended_action_message = "**Operations**\n";
        recommended_action_message += "1. If the node type above is SEVCON, Restart the stack. If same issue happens again, notify Engineering\n";
        recommended_action_message += "2. If the node type above is AMC, Restart the robot with the key switch. If same issue happens again, notify Engineering\n";
        recommended_action_message += "**Engineering**\n";
        recommended_action_message += "Escalate to senior Eng.\n";

        return false;
    }

    if (!node_to_start->wait_for_valid_state())
    {
        ROS_FATAL_STREAM("[DS402Driver]: Timeout waiting for valid state for node " << (unsigned)node_to_start->get_id());
        description += "/Failed to find valid state for node ";
        description += std::to_string(node_to_start->get_id());
        description += "/";

        technical_error_message = description;

        summary_error_message = "A software error occured while trying to initialize node ";
        summary_error_message += std::to_string(node_to_start->get_id());
        summary_error_message += " which is of node type ";
        summary_error_message += node_to_start->m_node_type;
        summary_error_message += "\n";

        recommended_action_message = "**Operations**\n";
        recommended_action_message += "1. If the node type above is SEVCON, Restart the stack. If same issue happens again, notify Engineering\n";
        recommended_action_message += "2. If the node type above is AMC, Restart the robot with the key switch. If same issue happens again, notify Engineering\n";
        recommended_action_message += "**Engineering**\n";
        recommended_action_message += "Escalate to senior Eng.\n";
        return false;
    }
    else
    {
        ROS_INFO_STREAM("[DS402Driver]: Found valid state for node: " << (unsigned)node_to_start->get_id());
    }

    State402::InternalState state = node_to_start->getState();

    if (state == State402::InternalState::Fault)
    {
        ROS_WARN_STREAM("[DS402Driver]: Fault state for node: " << (unsigned)node_to_start->get_id());
    }

    node_to_start->setStarted(true);

    return true;
}

bool DS402Driver::startNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    boost::mutex::scoped_lock lock(m_node_mutex);

    for (auto& node_pair : m_nodes) {
        if (!startNode(node_pair.first, description, technical_error_message, summary_error_message, recommended_action_message))
            return false;
    }

    initializeReconfigure();
    return true;
}

bool DS402Driver::InitializeSingle(const std::string &controller_type, uint8_t node_id)
{

    bool ret = true;
    if (!checkHasID(node_id))
    {

        std::shared_ptr<DS402Node> n;

        if (controller_type == "AMC")
            n = std::make_shared<AMCNode>(m_master->core, node_id, m_nh, m_pnh, m_loop_rate, m_gear_map[node_id], m_polarity_map[node_id], m_homing_map[node_id]);
        else if (controller_type == "SEVCON")
            n = std::make_shared<SEVCONNode>(m_master->core, node_id, m_nh, m_pnh, m_loop_rate, m_gear_map[node_id], m_polarity_map[node_id]);

        n->initialize();
        ret = n->unregister_alive();

        if (ret)
        {
            addNode(node_id, n);
            m_software_error_threads[node_id] = std::thread([this, n, node_id]{
                n->waitForErrorState<MotorDriver>(*this, &MotorDriver::handleNodeSoftwareError, node_id);
            });

        }
    }

    return ret;
}

bool DS402Driver::initializeFromMap(const std::string &controller_type, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    bool success = true;
    assert((controller_type == "AMC") || (controller_type == "SEVCON"));
    
    for (auto &it : m_id_modes)
    {

        bool ret = InitializeSingle(controller_type, it.first);
        if (!ret)
        {
            success = false;
            ROS_ERROR_STREAM("[DS402Driver]: Failed to Initialize node: " << (unsigned)it.first);

            technical_error_message = "N/A\n";

            if (controller_type == "AMC")
            {
                summary_error_message = "Either the node ";
                summary_error_message += std::to_string(it.first);
                summary_error_message += " , which is an AMC node, is invisible on the CAN bus, or the entire CAN bus is compromised\n";

                recommended_action_message = "**Operator**\n";
                recommended_action_message += "1. Restart the stack, if the same error happens again: Escalate to Engineering\n";
                recommended_action_message += "**Engineering**\n";
                recommended_action_message += "1. In a new terminal, run the candump tool on the canfast interface. If there is no traffic, the entire bus is compromised. Restart with keyswitch. Try again\n";
                recommended_action_message += "\tIf there is traffic, then this particular node seems compromised. Restart with keyswitch. Try again\n";

                recommended_action_message += "2. If after restarting with key switch, Escalate to senior Eng\n";
            
            }

            if (controller_type == "SEVCON")
            {
                summary_error_message = "Either the node ";
                summary_error_message += std::to_string(it.first);
                summary_error_message += " , which is an SEVCON node, is invisible on the CAN bus, or the entire CAN bus is compromised\n";

                recommended_action_message = "**Operator**\n";
                recommended_action_message += "1. Restart the stack, if the same error happens again: Escalate to Engineering\n";
                recommended_action_message += "**Engineering**\n";
                recommended_action_message += "1. Start the stack, do not yet initialize.\n";
                recommended_action_message += "2. In another terminal, use a rosservice call to turn on the logic of the sevcons. This corresponds to writing a 1 to register 64.\n";
                recommended_action_message += "3. In another terminal, use the candump tool on canslow. Check to see if all heartbeats of nodes 1 2 3 4 are visible.\n";
                recommended_action_message += "4. If one of the nodes is not visible, escalate to senior Eng.\n";
                recommended_action_message += "5. If all nodes are visible, proceed to initialize. If the initialization step fails again, escalate to senior Eng.\n";
                
            }
        }
    }

    return success;
}
