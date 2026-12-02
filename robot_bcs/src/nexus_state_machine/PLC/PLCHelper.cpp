#include "PLCHelper.h"
#include "ValToString.h"
#include <algorithm>
#include <iterator>
#include <ros/console.h>

PLCHelper::PLCHelper() {}
PLCHelper::~PLCHelper() {}

void PLCHelper::engageDeltaBrakes(bool left, bool mid, bool right) const
{
    int val = 0;
    bool v = val;

    if (left)
        ModbusInterface::instance()->writeRegister(52, v);
    if (mid)
        ModbusInterface::instance()->writeRegister(53, v);
    if (right)
        ModbusInterface::instance()->writeRegister(54, v);
}

void PLCHelper::turnLightsOn() const
{
    enableLights(1);
}

void PLCHelper::turnLightsOff() const
{
    enableLights(0);
}

void PLCHelper::disengageDeltaBrakes(bool left, bool mid, bool right) const
{
    int val = 1;
    bool v = val;

    if (!left)
        ModbusInterface::instance()->writeRegister(52, v);
    if (!mid)
        ModbusInterface::instance()->writeRegister(53, v);
    if (!right)
        ModbusInterface::instance()->writeRegister(54, v);
}

void PLCHelper::deltaLeftGripClose() const
{
    ModbusInterface::instance()->writeRegister(58, 1);
}

void PLCHelper::deltaLeftGripOpen() const
{
    ModbusInterface::instance()->writeRegister(58, 0);
}

void PLCHelper::virtualStart() const
{
    ModbusInterface::instance()->writeRegister(103, 1);
}

uint16_t PLCHelper::deltaLeftFeedback() const
{
    uint16_t r27_data;
    ModbusInterface::instance()->readRegister(27, 1, &r27_data);
    return r27_data;
}

uint16_t PLCHelper::batteryVoltage() const
{
    uint16_t r66_data;
    ModbusInterface::instance()->readRegister(66, 1, &r66_data);
    return r66_data;
}

// 67, 69, 71, & 73 for currents
uint16_t PLCHelper::current67() const
{
    uint16_t data;
    ModbusInterface::instance()->readRegister(67, 1, &data);
    return data;
}

uint16_t PLCHelper::current69() const
{
    uint16_t data;
    ModbusInterface::instance()->readRegister(69, 1, &data);
    return data;
}

uint16_t PLCHelper::current71() const
{
    uint16_t data;
    ModbusInterface::instance()->readRegister(71, 1, &data);
    return data;
}

uint16_t PLCHelper::current73() const
{
    uint16_t data;
    ModbusInterface::instance()->readRegister(73, 1, &data);
    return data;
}

bool PLCHelper::frontLidar() const
{
    uint16_t data;
    ModbusInterface::instance()->readRegister(6, 1, &data);
    return data != 0;
}

bool PLCHelper::rearLidar() const
{
    uint16_t data;
    ModbusInterface::instance()->readRegister(7, 1, &data);
    return data != 0;
}

void PLCHelper::deltaMidGripClose() const
{
    ModbusInterface::instance()->writeRegister(59, 1);
}

void PLCHelper::deltaMidGripOpen() const
{
    ModbusInterface::instance()->writeRegister(59, 0);
}

uint16_t PLCHelper::deltaMidFeedback() const
{
    uint16_t r28_data;
    ModbusInterface::instance()->readRegister(28, 1, &r28_data);
    return r28_data;
}

void PLCHelper::deltaRightGripClose() const
{
    ModbusInterface::instance()->writeRegister(60, 1);
}

void PLCHelper::deltaRightGripOpen() const
{
    ModbusInterface::instance()->writeRegister(60, 0);
}

uint16_t PLCHelper::deltaRightFeedback() const
{
    uint16_t r29_data;
    ModbusInterface::instance()->readRegister(29, 1, &r29_data);
    return r29_data;
}

void PLCHelper::deltaLeftBlowClose() const
{
    ModbusInterface::instance()->writeRegister(55, 1);
}

void PLCHelper::deltaLeftBlowOpen() const
{
    ModbusInterface::instance()->writeRegister(55, 0);
}

void PLCHelper::deltaMidBlowClose() const
{
    ModbusInterface::instance()->writeRegister(56, 1);
}

void PLCHelper::deltaMidBlowOpen() const
{
    ModbusInterface::instance()->writeRegister(56, 0);
}

void PLCHelper::deltaRightBlowClose() const
{
    ModbusInterface::instance()->writeRegister(57, 1);
}

void PLCHelper::deltaRightBlowOpen() const
{
    ModbusInterface::instance()->writeRegister(57, 0);
}

void PLCHelper::enableDeltas(bool left, bool mid, bool right) const
{

    int val_l = left ? 1 : 0;
    int val_m = mid ? 1 : 0;
    int val_r = right ? 1 : 0;

    ModbusInterface::instance()->writeRegister(49, val_l);
    ModbusInterface::instance()->writeRegister(50, val_m);
    ModbusInterface::instance()->writeRegister(51, val_r);
}

void PLCHelper::enableHeight(int val) const
{
    ModbusInterface::instance()->writeRegister(61, val);
}

void PLCHelper::enablePropulsionLogic(int val) const
{
    ModbusInterface::instance()->writeRegister(64, val); // logic power
}

void PLCHelper::enableDeltaLogic(int val) const
{
    ModbusInterface::instance()->writeRegister(105, val); // logic power
}

void PLCHelper::enablePropulsionMotors(int val) const
{
    ModbusInterface::instance()->writeRegister(94, val); // power power
}

void PLCHelper::enableSteering(int val) const
{
    ModbusInterface::instance()->writeRegister(65, val); // just one power
}

void PLCHelper::enableAirCompressor(int val) const
{
    ModbusInterface::instance()->writeRegister(42, val);
}

void PLCHelper::enableBodyLights(int val) const
{
    ModbusInterface::instance()->writeRegister(48, val);
}

void PLCHelper::enableLights(int val) const
{
    ModbusInterface::instance()->writeRegister(98, val);
}

void PLCHelper::writeState(int pos) const
{
    int bitval = 0;
    SET_BIT(bitval, pos);
    ModbusInterface::instance()->writeRegister(100, bitval);
}

void PLCHelper::displayErrorMessage(const std::vector<std::string> &msg) const
{
    for (auto i : msg)
        ROS_INFO(i.c_str());
}

bool PLCHelper::isShutDownPressed() const
{
    uint16_t r1_data;
    ModbusInterface::instance()->readRegister(1, 1, &r1_data);
    return r1_data;
}

bool PLCHelper::isPowerButtonPressed() const
{
    uint16_t r0_data;
    ModbusInterface::instance()->readRegister(0, 1, &r0_data);
    return r0_data;
}

std::map<uint8_t, std::vector<std::string>> PLCHelper::getErrorRegisters()
{
    std::map<uint8_t, std::vector<std::string>> error_registers;

    error_registers[1] = getClass1ErrorRegisters();
    error_registers[2] = getClass2ErrorRegisters();
    error_registers[3] = getClass3ErrorRegisters();

    return error_registers;
}

bool PLCHelper::isManualMode()
{
    uint16_t r2_data;
    ModbusInterface::instance()->readRegister(2, 1, &r2_data);
    return r2_data;
}

std::vector<std::string> PLCHelper::getClass1ErrorRegisters() const
{
    uint16_t r88_data;
    ModbusInterface::instance()->readRegister(88, 1, &r88_data);
    return r88_val_to_string(r88_data);
}

std::vector<std::string> PLCHelper::getClass2ErrorRegisters() const
{
    std::vector<int> registers = {89, 90, 91, 107};
    std::vector<std::function<std::vector<std::string>(uint16_t)>> conversionFunctions = {
        &r89_val_to_string,
        &r90_val_to_string,
        &r91_val_to_string,
        &r107_val_to_string};

    std::vector<std::string> c2_vec;

    for (int i = 0; i < registers.size(); ++i)
    {
        uint16_t data;
        ModbusInterface::instance()->readRegister(registers[i], 1, &data);
        std::vector<std::string> vec = (conversionFunctions[i])(data);
        c2_vec.insert(c2_vec.end(), vec.begin(), vec.end());
    }

    return c2_vec;
}

std::vector<std::string> PLCHelper::getClass3ErrorRegisters() const
{
    uint16_t r108_data;
    ModbusInterface::instance()->readRegister(108, 1, &r108_data);
    return r108_val_to_string(r108_data);
}

void PLCHelper::sendHeartbeat()
{
    ModbusInterface::instance()->writeRegister(86, 1);
}
