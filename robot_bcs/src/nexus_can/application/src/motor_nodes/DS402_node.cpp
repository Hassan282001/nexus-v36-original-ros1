#include "motor_nodes/motor_node.h"
#include <bitset>
#include "amc/interpret_system_status.h"

DS402Node::DS402Node(kaco::Core& core,  uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, std::string node_type) 
	: MotorNode(core, node_id, nh, pnh, loop_rate, node_type)
{ 
    m_statuswordhandler = std::make_shared<StatusWordHandler>(m_device, m_id);
    m_operation_enabled = false;
    m_alive = false;
    m_device_alive_callback_functional = std::bind(&DS402Node::device_alive_callback, this);
}

DS402Node::~DS402Node()
{
    m_core.nmt.unregister_device_alive_callback(m_id);
}

bool DS402Node::setupHeartbeatConsumer(uint16_t time)
{
    m_heartbeat = std::make_shared<HeartBeatConsumer>(*m_device, m_core, m_id, *this);
    return m_heartbeat->setupHeartBeatProtocol(time);
}

void DS402Node::initialize()
{
    m_core.nmt.register_device_alive_callback(m_id, m_device_alive_callback_functional);
    m_core.nmt.discover_node(m_id);
}

void DS402Node::device_alive_callback()
{
    m_alive = true;
    std::unique_lock<std::mutex> lock(m_alive_mutex);
    m_alive_cond.notify_one();
}

bool DS402Node::unregister_alive()
{
    std::unique_lock<std::mutex> lock(m_alive_mutex);        
    auto now = std::chrono::system_clock::now();

    if (m_alive_cond.wait_until(lock, now + std::chrono::milliseconds(3000), 
                                     [this](){return this->m_alive == true;}))
    {
        m_core.nmt.unregister_device_alive_callback(m_id);
        return true;   
    }
    else
    {
        m_core.nmt.unregister_device_alive_callback(m_id);
        return false;
    }
    
}

void DS402Node::process_state(const kaco::Value &value)
{

    State402::InternalState state = m_statuswordhandler->handleStatusWord(value);

    if (m_operation_enabled && (state != State402::InternalState::Operation_Enable) && !m_disabling)
    {
        m_operation_enabled = false;
        State402::print_state(state, m_id);
        
        // Execute the following in a detached thread.
        std::thread([this, state]() {
            std::string technical_error_message;
            technical_error_message = "[";
            technical_error_message += m_node_type;
            technical_error_message += "]: ";
            technical_error_message += std::to_string(m_id);
            technical_error_message += " Exited operation enabled -> " + get_state_string(state) + "\n";

            std::string error_string;
            operationEnableFailHandle(error_string);
            technical_error_message += error_string;
            technical_error_message += '\n';
            ROS_ERROR(technical_error_message.c_str());

            std::string summary_error_message;
            summary_error_message = "The device with id " + std::to_string(m_id) + ", which is a " + m_node_type + " has spontaneously exited operation enabled state\n";
            summary_error_message += "It is now in state: ";
            summary_error_message += get_state_string(state);
            summary_error_message += "\n";
            summary_error_message += "This can mean a fault in operation occurred, or the power supplied to the motors is compromised. The technical error message may have more information\n";
            summary_error_message += "For example, if the arms are stuck or collision occurred, the delta controller would go into a fault reactive state. (this only applies if the node in question is an AMC node)\n";
            summary_error_message += "For example, if the e-stop loop is triggered, power is cutoff to all the actuators, and a SEVCON/AMC node may react first, triggering this error\n";

            std::string recommended_action_message;
            recommended_action_message = "**Operations**\n";
            recommended_action_message += "1. Restart the Stack\n"; // Note the change here, using '+='
            recommended_action_message += "\tIf it fails to initialize, check error log for further instruction.\n";
            recommended_action_message += "\tIf it initializes, but the same error happens again shortly after operating, escalate to Engineering\n";

            setErrorMessage(technical_error_message, 
                            summary_error_message,
                            recommended_action_message);
            setSoftwareError(true);
        }).detach();
        
        return;
    }
}

int DS402Node::operation_enable()
{
    if (m_operation_enabled)
    {
        ROS_WARN_STREAM("[DS402Node]: [WARN]: Already in operation enabled! Node :" << (unsigned)m_id);
        return 1;
    }

    State402::InternalState state = m_statuswordhandler->m_state.getState();

    while (!(state == State402::InternalState::Operation_Enable))
    {
        if (!m_statuswordhandler->transition_next(true))
            return 0;
        state = m_statuswordhandler->m_state.getState();
    };

    m_operation_enabled = true;
    m_disabling = false;
    return 1;
}

int DS402Node::operation_disable()
{
    if (!m_operation_enabled)
    {
        ROS_WARN_STREAM("[DS402Node]: [WARN]: Already in operation disabled! Node :" << (unsigned)m_id);
        return 1;
    }

    m_disabling = true;

    State402::InternalState state = m_statuswordhandler->m_state.getState();

    while (!(state == State402::InternalState::Switch_On_Disabled))
    {
        if (!m_statuswordhandler->transition_next(false))
            return 0;
        state = m_statuswordhandler->m_state.getState();
    };

    State402::print_state(state, get_id());
    m_operation_enabled = false;
    m_disabling = false;
    return 1;
}

State402::InternalState DS402Node::getState() const
{
    return m_statuswordhandler->m_state.getState();
}

bool DS402Node::wait_for_valid_state() const
{
    bool timeout = m_statuswordhandler->m_state.waitForValidState();
    return timeout;
}

std::shared_ptr<StatusWordHandler> DS402Node::getStatusHandler() const
{
    return m_statuswordhandler;
}

bool DS402Node::wait_for_switch_on_disabled() const
{
    State402::InternalState state = State402::InternalState::Switch_On_Disabled;
    bool timeout = m_statuswordhandler->m_state.waitForSpecificState(state);
    return timeout;
}
