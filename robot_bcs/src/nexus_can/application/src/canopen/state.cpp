
#include "canopen/state.h"
#include <ros/console.h>

std::string get_state_string(State402::InternalState state)
{
    std::string state_string;
    switch (state)
    {
    case State402::InternalState::Start:
        state_string = "Start or Unknown";
        break;
    case State402::InternalState::Not_Ready_To_Switch_On:
        state_string = "Not ready to switch on";
        break;
    case State402::InternalState::Switch_On_Disabled:
        state_string = "Switch on disabled";
        break;
    case State402::InternalState::Ready_To_Switch_On:
        state_string = "Ready to switch on";
        break;
    case State402::InternalState::Switched_On:
        state_string = "Switched on";
        break;
    case State402::InternalState::Operation_Enable:
        state_string = "Operation Enabled";
        break;
    case State402::InternalState::Quick_Stop_Active:
        state_string = "Quick_Stop_Active";
        break;
    case State402::InternalState::Fault_Reaction_Active:
        state_string = "Fault_Reaction_Active";
        break;
    case State402::InternalState::Fault:
        state_string = "Fault";
        break;
    default:
        state_string = "Invalid";
        break;
    }
    return state_string;
}

void State402::print_state(State402::InternalState state, uint8_t id)
{
    ROS_INFO_STREAM("[DS402 Node]: Node: " << (unsigned)id << ": " << get_state_string(state));
}

State402::InternalState State402::getState()
{
    boost::mutex::scoped_lock lock(mutex_);
    return state_;
}

State402::InternalState State402::read(uint16_t sw)
{
    static const uint16_t r = (1 << SW_Ready_To_Switch_On);
    static const uint16_t s = (1 << SW_Switched_On);
    static const uint16_t o = (1 << SW_Operation_enabled);
    static const uint16_t f = (1 << SW_Fault);
    static const uint16_t q = (1 << SW_Quick_stop);
    static const uint16_t d = (1 << SW_Switch_on_disabled);

    InternalState new_state = Unknown;

    uint16_t state = sw & (d | q | f | o | s | r);
    switch (state)
    {
    //   ( d | q | f | o | s | r ):
    case (0 | 0 | 0 | 0 | 0 | 0):
    case (0 | q | 0 | 0 | 0 | 0):
        new_state = Not_Ready_To_Switch_On;
        break;

    case (d | 0 | 0 | 0 | 0 | 0):
    case (d | q | 0 | 0 | 0 | 0):
        new_state = Switch_On_Disabled;
        break;

    case (0 | q | 0 | 0 | 0 | r):
        new_state = Ready_To_Switch_On;
        break;

    case (0 | q | 0 | 0 | s | r):
        new_state = Switched_On;
        break;

    case (0 | q | 0 | o | s | r):
        new_state = Operation_Enable;
        break;

    case (0 | 0 | 0 | o | s | r):
        new_state = Quick_Stop_Active;
        break;

    case (0 | 0 | f | o | s | r):
    case (0 | q | f | o | s | r):
        new_state = Fault_Reaction_Active;
        break;

    case (0 | 0 | f | 0 | 0 | 0):
    case (0 | q | f | 0 | 0 | 0):
        new_state = Fault;
        break;

    default:
        ROS_ERROR_STREAM("Controller is currently in unknown state");
    }
    boost::mutex::scoped_lock lock(mutex_);
    if (new_state != state_)
    {
        state_ = new_state;
        cond_.notify_all();
    }

    return state_;
}

bool State402::waitForNewState(const time_point &abstime, State402::InternalState &state)
{
    boost::mutex::scoped_lock lock(mutex_);
    while (state_ == state && cond_.wait_until(lock, abstime) == boost::cv_status::no_timeout)
    {
    }
    bool res = state != state_;
    state = state_;
    return res;
}

bool State402::waitForValidState()
{
    const double timeout = 2.5;
    auto start = boost::chrono::high_resolution_clock::now();
    while ((!isValid()))
    {
        auto now = boost::chrono::high_resolution_clock::now();
        boost::chrono::duration<double> time_span = boost::chrono::duration_cast<boost::chrono::duration<double>>(now - start);
        if (time_span.count() > timeout)
            return false;
    }

    return true;
}

bool State402::waitForSpecificState(const State402::InternalState &state)
{
    const double timeout = 5.0;
    auto start = boost::chrono::high_resolution_clock::now();
    while ((!isSpecific(state)))
    {
        auto now = boost::chrono::high_resolution_clock::now();
        boost::chrono::duration<double> time_span = boost::chrono::duration_cast<boost::chrono::duration<double>>(now - start);
        if (time_span.count() > timeout)
            return false;
    }

    return true;
}

bool State402::isValid()
{
    boost::mutex::scoped_lock lock(mutex_);
    return (state_ == State402::InternalState::Operation_Enable) ||
           (state_ == State402::InternalState::Switch_On_Disabled) ||
           (state_ == State402::InternalState::Fault) ||
           (state_ == State402::InternalState::Ready_To_Switch_On) ||
           (state_ == State402::InternalState::Switched_On) ||
           (state_ == State402::InternalState::Quick_Stop_Active);
}

bool State402::isSpecific(const State402::InternalState &state)
{
    boost::mutex::scoped_lock lock(mutex_);
    return (state_ == state);
}
