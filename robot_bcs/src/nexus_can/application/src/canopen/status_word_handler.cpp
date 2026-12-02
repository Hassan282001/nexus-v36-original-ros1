#include "canopen/status_word_handler.h"
#include <ros/console.h>

StatusWordHandler::StatusWordHandler(std::shared_ptr<kaco::Device> device, uint8_t id) : m_device(device), m_id(id)
{
    m_state.setID(m_id);
    m_received_state = false;
}

StatusWordHandler::~StatusWordHandler()
{
}

State402::InternalState StatusWordHandler::handleStatusWord(const kaco::Value &value)
{
    {
        boost::mutex::scoped_lock lock(mutex_);
        m_status_word = uint16_t(value);
    }

    m_received_state = true;
    return m_state.read(m_status_word);
}

bool StatusWordHandler::hasReceivedState() const
{
    return m_received_state;
}

void StatusWordHandler::setState(State402::InternalState state)
{
    m_state.setState(state);
}

bool StatusWordHandler::checkTargetReached()
{
    uint16_t state;
    {
        boost::mutex::scoped_lock lock(mutex_);
        state = m_status_word & (m_target_reached_bit);
    }

    if (state)
        return true;
    else
        return false;
}

// TODO investigate this behavior by checking how long the loop takes typically.
void StatusWordHandler::waitForUnSetTarget(const double &timeout)
{
    auto start = boost::chrono::high_resolution_clock::now();
    boost::chrono::duration<double> time_span;
    while (checkTargetReached())
    {
        std::this_thread::sleep_for (std::chrono::milliseconds(10));
        auto now = boost::chrono::high_resolution_clock::now();
        time_span = boost::chrono::duration_cast<boost::chrono::duration<double>>(now - start);
        if (time_span.count() > timeout)
            return;
    }
    return;
}

int StatusWordHandler::waitForSetTarget(const double &timeout)
{

    auto start = boost::chrono::high_resolution_clock::now();
    boost::chrono::duration<double> time_span;
    while (!checkTargetReached())
    {
        std::this_thread::sleep_for (std::chrono::milliseconds(10));
        auto now = boost::chrono::high_resolution_clock::now();
        time_span = boost::chrono::duration_cast<boost::chrono::duration<double>>(now - start);
        if (time_span.count() > timeout)
            return 0;
    }
    return 1;
}

int StatusWordHandler::transition_next(bool uptransition)
{
    State402::InternalState current_state = m_state.getState();

    if ((current_state == State402::InternalState::Start) || (current_state == State402::InternalState::Unknown) || (current_state == State402::InternalState::Not_Ready_To_Switch_On))
    {
        ROS_WARN_STREAM("[StatusWordHandler]: Unexpected state for node: " << (unsigned)m_device->get_node_id());
        return 0;
    }
    else if ((current_state == State402::InternalState::Operation_Enable && uptransition) ||
             (current_state == State402::InternalState::Switch_On_Disabled && !uptransition))
    {
        return 1;
    }
    else
    {
        if (current_state == State402::InternalState::Fault)
        {
            ROS_WARN_STREAM("[StatusWordHandler]: Fault state for node: " << (unsigned)m_device->get_node_id());
        }

        State402::InternalState next;

        if (uptransition)
        {
            next = Command402::nextStateForEnabling(current_state);
        }
        else
        {
            next = Command402::nextStateForDisabling(current_state);
        }

        if (!switchStates(current_state, next))
            return 0;
    }
    return 1;
}

int StatusWordHandler::switchStates(const State402::InternalState &from, const State402::InternalState &to)
{
    const kaco::Value &value = m_device->get_entry("controlword", kaco::ReadAccessMethod::sdo);
    uint16_t cw = uint16_t(value);
    Command402::setTransition(cw, from, to);

    m_device->set_entry("controlword", cw, kaco::WriteAccessMethod::sdo);

    const boost::chrono::seconds state_switch_timeout_(12);
    time_point abstime = get_abs_time(state_switch_timeout_);
    State402::InternalState state = from;
    if (!m_state.waitForNewState(abstime, state))
    {
        ROS_ERROR_STREAM("[ERROR]: Node: " << (unsigned)m_id << " Timeout on state Switching " << get_state_string(from) << " to " << get_state_string(to));
        return 0;
    }

    if (!(state == to))
    {
        ROS_ERROR_STREAM("[ERROR]: Node: " << (unsigned)m_id << " Failed to Switch: " << get_state_string(from) << " to " << get_state_string(to) << " current state " << get_state_string(state));
        return 0;
    }

    return 1;
}
