#include "ValToString.h"
#include <vector>

std::string concatenate_error_string(const std::vector<std::string> &in_vec)
{
    std::string err = "/";
    for (const auto &i : in_vec)
    {
        err += i;
        err += "/";
    }

    return err;
}

std::vector<std::string> r88_val_to_string(const uint16_t data)
{
    std::vector<std::string> err;

    if (CHECK_BIT(data, 8))
        err.push_back("D3_GRIP_OPEN_FAIL");
    if (CHECK_BIT(data, 7))
        err.push_back("D2_GRIP_OPEN_FAIL");
    if (CHECK_BIT(data, 6))
        err.push_back("D1_GRIP_OPEN_FAIL");
    if (CHECK_BIT(data, 5))
        err.push_back("D3_GRIP_CLOSE_FAIL");
    if (CHECK_BIT(data, 4))
        err.push_back("D2_GRIP_CLOSE_FAIL");
    if (CHECK_BIT(data, 3))
        err.push_back("D1_GRIP_CLOSE_FAIL");
    if (CHECK_BIT(data, 2))
        err.push_back("D3_BLOW_OFF_FAIL");
    if (CHECK_BIT(data, 1))
        err.push_back("D2_BLOW_OFF_FAIL");
    if (CHECK_BIT(data, 0))
        err.push_back("D1_BLOW_OFF_FAIL");
    return err;
}

std::vector<std::string> r89_val_to_string(const uint16_t data)
{
    std::vector<std::string> err;
    if (CHECK_BIT(data, 15))
        err.push_back("POE1_OFF_FAIL");
    if (CHECK_BIT(data, 14))
        err.push_back("BARLIGHT2_OFF_FAIL");
    if (CHECK_BIT(data, 13))
        err.push_back("BARLIGHT1_OFF_FAIL");
    if (CHECK_BIT(data, 12))
        err.push_back("COMPRESSOR_OFF_FAIL");
    if (CHECK_BIT(data, 11))
        err.push_back("D3_GRIPVOLTAGE_OFF_FAIL");
    if (CHECK_BIT(data, 10))
        err.push_back("D2_GRIPVOLTAGE_OFF_FAIL");
    if (CHECK_BIT(data, 9))
        err.push_back("D1_GRIPVOLTAGE_OFF_FAIL");
    if (CHECK_BIT(data, 8))
        err.push_back("D3_OFF_FAIL");
    if (CHECK_BIT(data, 7))
        err.push_back("D2_OFF_FAIL");
    if (CHECK_BIT(data, 6))
        err.push_back("D1_OFF_FAIL");
    if (CHECK_BIT(data, 5))
        err.push_back("D3_BRAKE_OFF_FAIL");
    if (CHECK_BIT(data, 4))
        err.push_back("D2_BRAKE_OFF_FAIL");
    if (CHECK_BIT(data, 3))
        err.push_back("D1_BRAKE_OFF_FAIL");
    return err;
}

std::vector<std::string> r90_val_to_string(const uint16_t data)
{
    std::vector<std::string> err;
    if (CHECK_BIT(data, 13))
        err.push_back("D3_BLOW_ON_FAIL");
    if (CHECK_BIT(data, 12))
        err.push_back("D2_BLOW_ON_FAIL");
    if (CHECK_BIT(data, 11))
        err.push_back("D1_BLOW_ON_FAIL");
    if (CHECK_BIT(data, 10))
        err.push_back("WPS_HEIGHT_OFF_FAIL");
    if (CHECK_BIT(data, 9))
        err.push_back("COMPRESSOR_PURGE_OFF_FAIL");
    if (CHECK_BIT(data, 6))
        err.push_back("STEERING_OFF_FAIL");
    if (CHECK_BIT(data, 5))
        err.push_back("DRIVE_LOGIC_OFF_FAIL");
    if (CHECK_BIT(data, 4))
        err.push_back("DRIVE_RL_OFF_FAIL");
    if (CHECK_BIT(data, 3))
        err.push_back("DRIVE_RR_OFF_FAIL");
    if (CHECK_BIT(data, 2))
        err.push_back("DRIVE_FL_OFF_FAIL");
    if (CHECK_BIT(data, 1))
        err.push_back("DRIVE_FR_OFF_FAIL");
    if (CHECK_BIT(data, 0))
        err.push_back("POE2_OFF_FAIL");
    return err;
}

std::vector<std::string> r91_val_to_string(const uint16_t data)
{
    std::vector<std::string> err;

    if (CHECK_BIT(data, 15))
        err.push_back("DRIVE_RL_ON_FAIL");
    if (CHECK_BIT(data, 14))
        err.push_back("DRIVE_RR_ON_FAIL");
    if (CHECK_BIT(data, 13))
        err.push_back("DRIVE_FL_ON_FAIL");
    if (CHECK_BIT(data, 12))
        err.push_back("DRIVE_FR_ON_FAIL");
    if (CHECK_BIT(data, 11))
        err.push_back("BARLIGHT2_ON_FAIL");
    if (CHECK_BIT(data, 10))
        err.push_back("BARLIGHT1_ON_FAIL");
    if (CHECK_BIT(data, 9))
        err.push_back("D3_GRIPVOLTAGE_ON_FAIL");
    if (CHECK_BIT(data, 8))
        err.push_back("D2_GRIPVOLTAGE_ON_FAIL");
    if (CHECK_BIT(data, 7))
        err.push_back("D1_GRIPVOLTAGE_ON_FAIL");
    if (CHECK_BIT(data, 6))
        err.push_back("D3_ON_FAIL");
    if (CHECK_BIT(data, 5))
        err.push_back("D2_ON_FAIL");
    if (CHECK_BIT(data, 4))
        err.push_back("D1_ON_FAIL");
    if (CHECK_BIT(data, 3))
        err.push_back("D3_BRAKE_ON_FAIL");
    if (CHECK_BIT(data, 2))
        err.push_back("D2_BRAKE_ON_FAIL");
    if (CHECK_BIT(data, 1))
        err.push_back("D1_BRAKE_ON_FAIL");
    return err;
}

std::vector<std::string> r107_val_to_string(const uint16_t data)
{
    std::vector<std::string> err;

    if (CHECK_BIT(data, 15))
        err.push_back("BCS_ON_FAIL");
    if (CHECK_BIT(data, 14))
        err.push_back("BODYLIGHT_ON_FAIL");
    if (CHECK_BIT(data, 13))
        err.push_back("BODYLIGHT_OFF_FAIL");
    if (CHECK_BIT(data, 12))
        err.push_back("BATTERY_LOW");
    if (CHECK_BIT(data, 11))
        err.push_back("RINGLIGHT_OFF_FAIL");
    if (CHECK_BIT(data, 10))
        err.push_back("RINGLIGHT_ON_FAIL");
    if (CHECK_BIT(data, 9))
        err.push_back("LIDAR_OFF_FAIL");
    if (CHECK_BIT(data, 7))
        err.push_back("DELTA_LOGIC_ON_FAIL");
    if (CHECK_BIT(data, 6))
        err.push_back("WPS_HEIGHT_ON_FAIL");
    if (CHECK_BIT(data, 5))
        err.push_back("COMPRESSOR_ON_FAIL");
    if (CHECK_BIT(data, 4))
        err.push_back("RCS_ON_FAIL");
    if (CHECK_BIT(data, 3))
        err.push_back("COMPRESSOR_PURGE_ON_FAIL");
    if (CHECK_BIT(data, 2))
        err.push_back("STEERING_ON_FAIL");
    if (CHECK_BIT(data, 0))
        err.push_back("DRIVE_LOGIC_ON_FAIL");
    return err;
}

std::vector<std::string> r108_val_to_string(const uint16_t data)
{
    std::vector<std::string> err;

    if (CHECK_BIT(data, 4))
        err.push_back("PNEUMATIC_PRESSURE_LOW");
    if (CHECK_BIT(data, 3))
        err.push_back("DIGITAL_ESTOP");
    if (CHECK_BIT(data, 2))
        err.push_back("BCS_OFF_FAIL");
    if (CHECK_BIT(data, 1))
        err.push_back("RCS_OFF_FAIL");
    if (CHECK_BIT(data, 0))
        err.push_back("E_STOP_PRESSED");

    return err;
}
