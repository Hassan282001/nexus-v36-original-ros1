
#include "linak/linak_state.h"
#include <iostream>
#include "utility/check_bit.h"
#include <ros/console.h>

void LINAKState::read_status_flag(uint8_t sw, uint8_t id)
{
    std::lock_guard<std::mutex> scoped_lock(m_status_flag_mutex);
    m_status_flags.clear();
    if (CHECK_BIT(sw, 0))
        m_status_flags.push_back(StatusFlags::SF_EOS_in);

    if (CHECK_BIT(sw, 1))
        m_status_flags.push_back(StatusFlags::SF_EOS_out);

    if (CHECK_BIT(sw, 2))
        m_status_flags.push_back(StatusFlags::SF_Over_current);

    if (CHECK_BIT(sw, 3))
        m_status_flags.push_back(StatusFlags::SF_Running_out);

    if (CHECK_BIT(sw, 4))
        m_status_flags.push_back(StatusFlags::SF_Running_in);

    if (CHECK_BIT(sw, 5))
        m_status_flags.push_back(StatusFlags::SF_CanOpen_heartBeat_needed);
}

const std::vector<LINAKState::StatusFlags> &LINAKState::get_status_flag()
{
    std::lock_guard<std::mutex> scoped_lock(m_status_flag_mutex);
    return m_status_flags;
}

void LINAKState::read_error_code(uint8_t sw)
{

    std::lock_guard<std::mutex> scoped_lock(m_error_code_mutex);

    switch (sw)
    {
    case (0):
        m_error_code = ErrorCode::EC_No_error;
        break;
    case (1):
        m_error_code = ErrorCode::EC_Need_stop_command;
        break;
    case (2):
        m_error_code = ErrorCode::EC_Hall_error;
        break;
    case (3):
        m_error_code = ErrorCode::EC_Over_voltage;
        break;
    case (4):
        m_error_code = ErrorCode::EC_Under_voltage;
        break;
    case (5):
        m_error_code = ErrorCode::EC_Under_Failed_to_maintain_heartbeat;
        break;
    case (6):
        m_error_code = ErrorCode::EC_EOS_error;
        break;
    case (7):
        m_error_code = ErrorCode::EC_Temperature_error;
        break;
    case (8):
        m_error_code = ErrorCode::EC_Heartbeat_error;
        break;
    case (9):
        m_error_code = ErrorCode::EC_SMPS_error;
        break;
    case (10):
        m_error_code = ErrorCode::EC_Current_measurement;
        break;
    case (254):
        m_error_code = ErrorCode::EC_Internal_Fault;
        break;
    case (255):
        m_error_code = ErrorCode::EC_External_Fault;
        break;
    default:
        break;
    }
}

LINAKState::ErrorCode LINAKState::get_error_code()
{
    std::lock_guard<std::mutex> scoped_lock(m_error_code_mutex);
    return m_error_code;
}

void LINAKState::read_current_state(uint8_t sw, uint8_t id)
{

    if (sw == 0)
    {
        m_current_state.m_running = false;
        m_current_state.m_fault = false;
        m_current_state.m_measured_current = 0;
    }
    else if ((sw >= 1) && (sw <= 250))
    {
        m_current_state.m_running = true;
        m_current_state.m_fault = false;
        m_current_state.m_measured_current = sw;
    }
    else if (sw == 254)
    {
        m_current_state.m_fault = true;
        ROS_ERROR_STREAM("[LINAKNode]: Fault in current measurement circuit " << id);
    }
    return;
}
