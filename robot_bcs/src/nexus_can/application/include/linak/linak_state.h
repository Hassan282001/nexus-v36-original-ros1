#ifndef LINAK_STATE_H_
#define LINAK_STATE_H_

#include <mutex>
#include <thread>
#include <vector>

class LINAKState
{
public:
    enum StatusFlags
    {
        SF_EOS_in = 0,
        SF_EOS_out = 1,
        SF_Over_current = 2,
        SF_Running_out = 3,
        SF_Running_in = 4,
        SF_CanOpen_heartBeat_needed = 5,
        SW_Reserved0 = 6,
        SW_Reserved1 = 7,
        SW_UNKNOWN = -1
    };

    void read_status_flag(uint8_t sw, uint8_t id);
    const std::vector<StatusFlags> &get_status_flag();

    enum ErrorCode
    {
        EC_No_error = 0,
        EC_Need_stop_command = 1,
        EC_Hall_error = 2,
        EC_Over_voltage = 3,
        EC_Under_voltage = 4,
        EC_Under_Failed_to_maintain_heartbeat = 5,
        EC_EOS_error = 6,
        EC_Temperature_error = 7,
        EC_Heartbeat_error = 8,
        EC_SMPS_error = 9,
        EC_Current_measurement = 10,
        EC_Internal_Fault = 254,
        EC_External_Fault = 255,
        EC_UNKNOWN = -1
    };

    void read_error_code(uint8_t sw);

    ErrorCode get_error_code();

    struct CurrentState
    {
        bool m_running;
        uint8_t m_measured_current;
        bool m_fault;
    };

    void read_current_state(uint8_t sw, uint8_t id);

    LINAKState() {}

    CurrentState m_current_state;
private:
    uint8_t status_flags_;

    bool m_eos_in;
    bool m_eos_out;
    bool m_over_current;
    bool m_running_out;
    bool m_running_in;
    bool m_heartbeat_needed;

    ErrorCode m_error_code = ErrorCode::EC_UNKNOWN;
    std::vector<StatusFlags> m_status_flags = {StatusFlags::SW_UNKNOWN};

    uint8_t m_speed;

    std::mutex m_error_code_mutex;
    std::mutex m_status_flag_mutex;
};

#endif