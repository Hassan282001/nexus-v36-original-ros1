#include "amc/interpret_system_status.h"
#include "utility/check_bit.h"
#include <ros/console.h>
#include <sstream>

double encoder_sin_input_conversion(const int16_t val)
{
    return static_cast<double>(val) * SF1_drive_to_physical;
}

double encoder_cos_input_conversion(const int16_t val)
{
    return static_cast<double>(val) * SF1_drive_to_physical;
}

double encoder_health_conversion(const int16_t val)
{
    return static_cast<double>(val) * SF1_drive_to_physical;
}

double encoder_sincos_error_window_conversion(const uint16_t val)
{
    return static_cast<double>(val) * SF1_drive_to_physical;
}

std::string interpret_encoder_fault_word_endat(const int16_t val, uint8_t node_id, bool &running_error)
{
    std::stringstream ss;
    bool err = false;
    bool shown = false;
    if (CHECK_BIT(val, 0))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "Light Source";
        ss << "/";
    }
    if (CHECK_BIT(val, 1))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "Signal Amplitude";
        ss << "/";
    }
    if (CHECK_BIT(val, 2))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "Position Value";
        ss << "/";
    }
    if (CHECK_BIT(val, 3))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        ss << "Over Voltage";
        ss << "/";
    }
    if (CHECK_BIT(val, 4))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "Under Voltage";
        ss << "/";
    }
    if (CHECK_BIT(val, 5))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "Over Current";
        ss << "/";
    }
    if (CHECK_BIT(val, 6))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "Battery";
        ss << "/";
    }
    if (CHECK_BIT(val, 7))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 7)";
        ss << "/";
    }
    if (CHECK_BIT(val, 8))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 8)";
        ss << "/";
    }
    if (CHECK_BIT(val, 9))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 9)";
        ss << "/";
    }
    if (CHECK_BIT(val, 10))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 10)";
        ss << "/";
    }
    if (CHECK_BIT(val, 11))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 11)";
        ss << "/";
    }
    if (CHECK_BIT(val, 12))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 12)";
        ss << "/";
    }
    if (CHECK_BIT(val, 13))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 13)";
        ss << "/";
    }
    if (CHECK_BIT(val, 14))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 14)";
        ss << "/";
    }
    if (CHECK_BIT(val, 15))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Encoder Fault Word]: ";
        }
        err = true;
        shown = true;
        ss << "RFU (bit 15)";
        ss << "/";
    }
    
    if (shown)
        ss << "\n";

    if (!running_error)
        running_error = err;
    return ss.str();
}

std::string interpret_event_action_status(const uint16_t val, uint8_t node_id, bool &running_error)
{
    std::stringstream ss;
    bool err = false;
    bool shown = false;
    if (CHECK_BIT(val, 0))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Bridge Status]: ";
        }
        err = true;
        shown = true;
        ss << "bridge enabled";
        ss << "/";
    }
    if (CHECK_BIT(val, 1))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Bridge Status]: ";
        }
        err = true;
        shown = true;
        ss << "dynamic brake enabled";
        ss << "/";
    }
    if (CHECK_BIT(val, 2))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Bridge Status]: ";
        }
        err = true;
        shown = true;
        ss << "stop enabled";
        ss << "/";
    }
    if (CHECK_BIT(val, 3))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Bridge Status]: ";
        }
        err = true;
        shown = true;
        ss << "positive stop enabled";
        ss << "/";
    }
    if (CHECK_BIT(val, 4))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Bridge Status]: ";
        }
        err = true;
        shown = true;
        ss << "negative stop enabled";
        ss << "/";
    }
    if (CHECK_BIT(val, 5))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Bridge Status]: ";
        }
        err = true;
        shown = true;
        ss << "positive torque inhibit active";
        ss << "/";
    }
    if (CHECK_BIT(val, 6))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Bridge Status]: ";
        }
        err = true;
        shown = true;
        ss << "negative torque inhibit active";
        ss << "/";
    }
    if (CHECK_BIT(val, 7))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Bridge Status]: ";
        }
        err = true;
        shown = true;
        ss << "external brake active";
        ss << "/";
    }
    if (shown)
        ss << "\n";

    if (!running_error)
        running_error = err;
    return ss.str();
}

std::string interpret_drive_protection_status(const uint16_t val, uint8_t node_id, bool &running_error)
{
    std::stringstream ss;
    bool err = false;
    bool shown = false;
    
    if (CHECK_BIT(val, 0))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "drive reset";
        ss << "/";
    }
    if (CHECK_BIT(val, 1))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "drive internal error";
        ss << "/";
    }
    if (CHECK_BIT(val, 2))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "short circuit";
        ss << "/";
    }
    if (CHECK_BIT(val, 3))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "current overshoot";
        ss << "/";
    }
    if (CHECK_BIT(val, 4))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "drive under voltage";
        ss << "/";
    }
    if (CHECK_BIT(val, 5))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "drive over voltage";
        ss << "/";
    }
    if (CHECK_BIT(val, 6))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [Drive Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "drive over temperature";
        ss << "/";
    }
    if (shown)
        ss << "\n";

    if (!running_error)
        running_error = err;
    return ss.str();
}

std::string interpret_system_protection_status(const uint16_t val, uint8_t node_id, bool &running_error)
{
    std::stringstream ss;
    bool err = false;
    bool shown = false;

    if (CHECK_BIT(val, 0))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "parameter restore error";
        ss << "/";
    }
    if (CHECK_BIT(val, 1))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "parameter store error";
        ss << "/";
    }
    if (CHECK_BIT(val, 2))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "invalid hall state";
        ss << "/";
    }
    if (CHECK_BIT(val, 3))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "phase sync error";
        ss << "/";
    }
    if (CHECK_BIT(val, 4))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "motor over temperature";
        ss << "/";
    }
    if (CHECK_BIT(val, 5))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "phase detection fault";
        ss << "/";
    }
    if (CHECK_BIT(val, 6))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "feedback sensor error";
        ss << "/";
    }
    if (CHECK_BIT(val, 7))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "motor over speed";
        ss << "/";
    }
    if (CHECK_BIT(val, 8))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "max measured position";
        ss << "/";
    }
    if (CHECK_BIT(val, 9))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "min measured position";
        ss << "/";
    }
    if (CHECK_BIT(val, 10))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "Comm. Error (Node Guarding)";
        ss << "/";
    }
    if (CHECK_BIT(val, 11))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "PWM Input broken wire";
        ss << "/";
    }
    if (CHECK_BIT(val, 12))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "Motion Engine Error";
        ss << "/";
    }
    if (CHECK_BIT(val, 13))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Protetion Status]: ";
        }
        err = true;
        shown = true;
        ss << "Motion engine abort";
        ss << "/";
    }
    if (shown)
        ss << "\n";
    if (!running_error)
        running_error = err;
    return ss.str();
}

std::string interpret_system_status_1(const uint16_t val, uint8_t node_id, bool &running_error)
{
    std::stringstream ss;
    bool err = false;
    bool shown = false;

    if (CHECK_BIT(val, 0))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "Log entry missed";
        ss << "/";
    }
    if (CHECK_BIT(val, 1))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = false;
        shown = true;
        ss << "software disable";
        ss << "/";
    }
    if (CHECK_BIT(val, 2))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "user disable";
        ss << "/";
    }
    if (CHECK_BIT(val, 3))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "user positive inhibit";
        ss << "/";
    }
    if (CHECK_BIT(val, 4))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "user negative inhibit";
        ss << "/";
    }
    if (CHECK_BIT(val, 5))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "current limiting";
        ss << "/";
    }
    if (CHECK_BIT(val, 6))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "%rcontinuous current foldback";
        ss << "/";
    }
    if (CHECK_BIT(val, 7))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "current loop saturated";
        ss << "/";
    }
    if (CHECK_BIT(val, 8))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "user under voltage";
        ss << "/";
    }
    if (CHECK_BIT(val, 9))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "user over voltage";
        ss << "/";
    }
    if (CHECK_BIT(val, 10))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "non-sinusoidal commutation";
        ss << "/";
    }
    if (CHECK_BIT(val, 11))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = false;
        shown = true;
        ss << "phase detect active";
        ss << "/";
    }
    if (CHECK_BIT(val, 12))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = false;
        shown = true;
        ss << "motion engine active";
        ss << "/";
    }
    if (CHECK_BIT(val, 13))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = false;
        shown = true;
        ss << "user auxiliary disable";
        ss << "/";
    }
    if (CHECK_BIT(val, 14))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = true;
        shown = true;
        ss << "shunt regulator active";
        ss << "/";
    }
    if (CHECK_BIT(val, 15))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 1]: ";
        }
        err = false;
        shown = true;
        ss << "phase detect done";
        ss << "/";
    }
    if (shown)
        ss << "\n";
    if (!running_error)
        running_error = err;
    return ss.str();
}

std::string interpret_system_status_2(const uint16_t val, uint8_t node_id, bool &running_error)
{
    std::stringstream ss;
    bool err = false;
    bool shown = false;

    if (CHECK_BIT(val, 3))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 2]: ";
        }
        err = true;
        shown = true;
        ss << "positive target velocity limit";
        ss << "/";
    }
    if (CHECK_BIT(val, 4))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 2]: ";
        }
        err = true;
        shown = true;
        ss << "negative target velocity limit";
        ss << "/";
    }
    
    if (CHECK_BIT(val, 7))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 2]: ";
        }
        err = true;
        shown = true;
        ss << "position following error";
        ss << "/";
    }
    if (CHECK_BIT(val, 8))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 2]: ";
        }
        err = true;
        shown = true;
        ss << "max target position limit";
        ss << "/";
    }
    if (CHECK_BIT(val, 9))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 2]: ";
        }
        err = true;
        shown = true;
        ss << "min target position limit";
        ss << "/";
    }
    
    if (shown)
        ss << "\n";
    if (!running_error)
        running_error = err;
    return ss.str();
}

std::string interpret_system_status_3(const uint16_t val, uint8_t node_id, bool &running_error)
{
    std::stringstream ss;
    bool err = false;
    bool shown = false;
    if (CHECK_BIT(val, 0))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = false;
        shown = true;
        ss << "PVT Buffer Full";
        ss << "/";
    }
    if (CHECK_BIT(val, 1))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = false;
        shown = true;
        ss << "PVT Buffer Empty";
        ss << "/";
    }
    if (CHECK_BIT(val, 2))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = false;
        shown = true;
        ss << "PVT Buffer Threshold";
        ss << "/";
    }
    if (CHECK_BIT(val, 3))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        ss << "PVT Buffer Failure";
        ss << "/";
    }
    if (CHECK_BIT(val, 4))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = false;
        shown = true;
        ss << "PVT Buffer Empty Stop";
        ss << "/";
    }
    if (CHECK_BIT(val, 5))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "PVT Buffer Sequence Error";
        ss << "/";
    }
    if (CHECK_BIT(val, 6))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = false;
        shown = true;
        ss << "Commanded Stop";
        ss << "/";
    }
    if (CHECK_BIT(val, 7))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = false;
        shown = true;
        ss << "User Stop";
        ss << "/";
    }
    if (CHECK_BIT(val, 8))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "Capture 1 Active";
        ss << "/";
    }
    if (CHECK_BIT(val, 9))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "Capture 2 Active";
        ss << "/";
    }
    if (CHECK_BIT(val, 10))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "Capture 3 Active";
        ss << "/";
    }
    if (CHECK_BIT(val, 11))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "Commanded Positive Limit";
        ss << "/";
    }
    if (CHECK_BIT(val, 12))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "Commanded Negative Limit";
        ss << "/";
    }
    if (CHECK_BIT(val, 13))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "Reserved bit 13";
        ss << "/";
    }
    if (CHECK_BIT(val, 14))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "Reserved bit 14";
        ss << "/";
    }
    if (CHECK_BIT(val, 15))
    {
        if (!shown)
        {
            ss << "[AMCNode]: ";
            ss << (unsigned)node_id;
            ss << ": [System Status 3]: ";
        }
        err = true;
        shown = true;
        ss << "Reserved bit 15";
        ss << "/";
    }
    if (shown)
        ss << "\n";
    if (!running_error)
        running_error = err;
    return ss.str();
}