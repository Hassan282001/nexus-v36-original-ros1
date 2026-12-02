#ifndef PLC_HELPER_H_
#define PLC_HELPER_H_

#define SET_BIT(var, pos) (var |= ((1 << pos)))

#include "modbus_interface.h"
#include "ClassError.h"
#include <vector>
#include <thread>

class PLCHelper
{
public:
    PLCHelper();
    ~PLCHelper();

    std::map<uint8_t, std::vector<std::string>> getErrorRegisters();

    void engageDeltaBrakes(bool, bool, bool) const;
    void disengageDeltaBrakes(bool, bool, bool) const;

    void enableDeltas(bool, bool, bool) const;
    void enableHeight(int) const;
    void enablePropulsionLogic(int) const;
    void enablePropulsionMotors(int) const;
    void enableDeltaLogic(int val) const;

    void enableSteering(int) const;
    void enableAirCompressor(int) const;
    void enableBodyLights(int) const;

    void enableLights(int) const;

    void writeState(int) const;

    void turnLightsOn() const;

    void turnLightsOff() const;

    void deltaLeftGripClose() const;
    void deltaLeftGripOpen() const;

    uint16_t deltaLeftFeedback() const;

    void deltaMidGripClose() const;
    void deltaMidGripOpen() const;

    uint16_t deltaMidFeedback() const;

    void deltaRightGripClose() const;
    void deltaRightGripOpen() const;

    uint16_t deltaRightFeedback() const;

    uint16_t batteryVoltage() const;
    uint16_t current67() const;
    uint16_t current69() const;
    uint16_t current71() const;
    uint16_t current73() const;

    bool frontLidar() const;
    bool rearLidar() const;

    std::vector<std::string> getClass1ErrorRegisters() const;
    std::vector<std::string> getClass2ErrorRegisters() const;
    std::vector<std::string> getClass3ErrorRegisters() const;

    void deltaLeftBlowClose() const;
    void deltaLeftBlowOpen() const;

    void deltaMidBlowClose() const;
    void deltaMidBlowOpen() const;

    void deltaRightBlowClose() const;
    void deltaRightBlowOpen() const;

    void displayErrorMessage(const std::vector<std::string> &) const;
    bool isShutDownPressed() const;
    bool isPowerButtonPressed() const;

    bool isManualMode();

    const std::vector<std::string> &getErrorMessage() const;
    void sendHeartbeat();
    void virtualStart() const;
};

#endif
