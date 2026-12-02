#ifndef _PLC_STATE_MACHINE_H
#define _PLC_STATE_MACHINE_H

#include "modbus_interface.h"
#include "PLCHelper.h"
#include "ros_interface.h"
#include "StateMachine.h"
#include "ClassError.h"

#include <thread>
#include <nexus_action_service_definition/softwareErrorAction.h>
#include <std_msgs/Bool.h>
#include <nexus_action_service_definition/GripperAction.h>
#include <nexus_action_service_definition/BlowAction.h>

#include <actionlib/server/simple_action_server.h>
#include <nexus_action_service_definition/virtualStart.h>
#include <nexus_action_service_definition/clearError.h>

#include <nexus_action_service_definition/resetCAN.h>
#include <nexus_action_service_definition/shutdownRobot.h>

#include <nexus_action_service_definition/enableDeltas.h>

#include <nexus_action_service_definition/enableCompressor.h>
#include <nexus_action_service_definition/turnOnLights.h>
#include <nexus_action_service_definition/contactorEngage.h>
#include <nexus_action_service_definition/shutdownRobot.h>
#include <nexus_action_service_definition/toggleSync.h>

#include <nexus_action_service_definition/deltaBrakes.h>
#include <nexus_action_service_definition/errorReport.h>

class PLCStateMachine : public StateMachine
{
public:
    PLCStateMachine(std::shared_ptr<ROSInterface> ros_interface, std::shared_ptr<PLCHelper>);

    void shutDownPressed();
    void powerButtonON();
    void softwareError();
    void softInitialize();
    void criticalError();

    enum GRIPPER_SELECT
    {
        G_LEFT,
        G_MID,
        G_RIGHT
    };

    std::shared_ptr<ROSInterface> m_ros_interface;
    std::shared_ptr<PLCHelper> m_plc_helper;

    bool toggleSync(std::string group, bool v);

private:
    void haltNodeGroup(std::string group, bool halt);
    void killNodeGroup(std::string group);

    bool enableDeltasCB(nexus_action_service_definition::enableDeltas::Request &req, nexus_action_service_definition::enableDeltas::Response &res);

    bool virtualStartServiceCb(nexus_action_service_definition::virtualStart::Request &req, nexus_action_service_definition::virtualStart::Response &res);
    bool clearErrorServiceCb(nexus_action_service_definition::clearError::Request &req, nexus_action_service_definition::clearError::Response &res);

    bool shutdownRobotCb(nexus_action_service_definition::shutdownRobot::Request &req, nexus_action_service_definition::shutdownRobot::Response &res);

    bool enableCompressorCb(nexus_action_service_definition::enableCompressor::Request &req, nexus_action_service_definition::enableCompressor::Response &res);

    bool turnOnLightsCb(nexus_action_service_definition::turnOnLights::Request &req, nexus_action_service_definition::turnOnLights::Response &res);

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::GripperAction>> m_left_gripper_as;
    void executeDeltaLeftGripperCB(const nexus_action_service_definition::GripperGoalConstPtr &goal);

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::GripperAction>> m_mid_gripper_as;
    void executeDeltaMidGripperCB(const nexus_action_service_definition::GripperGoalConstPtr &goal);

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::GripperAction>> m_right_gripper_as;
    void executeDeltaRightGripperCB(const nexus_action_service_definition::GripperGoalConstPtr &goal);

    void closeOpen(const nexus_action_service_definition::GripperGoalConstPtr &goal, const GRIPPER_SELECT &gripper);

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::BlowAction>> m_left_blow_as;
    void executeDeltaLeftBlowCB(const nexus_action_service_definition::BlowGoalConstPtr &goal);

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::BlowAction>> m_mid_blow_as;
    void executeDeltaMidBlowCB(const nexus_action_service_definition::BlowGoalConstPtr &goal);

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::BlowAction>> m_right_blow_as;
    void executeDeltaRightBlowCB(const nexus_action_service_definition::BlowGoalConstPtr &goal);

    void blow(const nexus_action_service_definition::BlowGoalConstPtr &goal, const GRIPPER_SELECT &gripper);

    bool engageContactorCb(nexus_action_service_definition::contactorEngage::Request &req, nexus_action_service_definition::contactorEngage::Response &res);

    bool deltaBrakesCb(nexus_action_service_definition::deltaBrakes::Request &rqt, nexus_action_service_definition::deltaBrakes::Response &rsp);
    bool deltaLeftBrakesCb(nexus_action_service_definition::deltaBrakes::Request &rqt, nexus_action_service_definition::deltaBrakes::Response &rsp);
    bool deltaMidBrakesCb(nexus_action_service_definition::deltaBrakes::Request &rqt, nexus_action_service_definition::deltaBrakes::Response &rsp);
    bool deltaRightBrakesCb(nexus_action_service_definition::deltaBrakes::Request &rqt, nexus_action_service_definition::deltaBrakes::Response &rsp);

    void softwareErrorCb(const nexus_action_service_definition::softwareErrorGoalConstPtr &g);

    nexus_action_service_definition::GripperResult m_gaction_left_result;
    nexus_action_service_definition::GripperResult m_gaction_mid_result;
    nexus_action_service_definition::GripperResult m_gaction_right_result;

    nexus_action_service_definition::BlowResult m_gblow_left_result;
    nexus_action_service_definition::BlowResult m_gblow_mid_result;
    nexus_action_service_definition::BlowResult m_gblow_right_result;

    bool m_actuator_initialize_success;

    enum States
    {
        ST_STANDBY,
        ST_STARTUP,
        ST_STARTUP_MANUAL,
        ST_ENABLED,
        ST_ENABLED_MANUAL,
        ST_DISABLED,
        ST_SHUTDOWN,
        ST_RESET_CAN,
        ST_INTERMEDIATE,
        ST_MAX_STATES
    };

    // Define the state machine state functions with event data type
    STATE_DECLARE(PLCStateMachine, Standby, NoEventData)
    EXIT_DECLARE(PLCStateMachine, ExitStandby)

    STATE_DECLARE(PLCStateMachine, Startup, NoEventData)
    ENTRY_DECLARE(PLCStateMachine, EntryStartup, NoEventData)

    STATE_DECLARE(PLCStateMachine, StartupManual, NoEventData)
    ENTRY_DECLARE(PLCStateMachine, EntryStartupManual, NoEventData)

    STATE_DECLARE(PLCStateMachine, Enabled, NoEventData)
    EXIT_DECLARE(PLCStateMachine, ExitEnabled)

    STATE_DECLARE(PLCStateMachine, EnabledManual, NoEventData)

    STATE_DECLARE(PLCStateMachine, Disabled, NoEventData)
    EXIT_DECLARE(PLCStateMachine, ExitDisabled)

    STATE_DECLARE(PLCStateMachine, Shutdown, NoEventData)

    STATE_DECLARE(PLCStateMachine, ResetCan, NoEventData)

    STATE_DECLARE(PLCStateMachine, Intermediate, NoEventData)

    BEGIN_STATE_MAP_EX
    STATE_MAP_ENTRY_ALL_EX(&Standby, 0, 0, &ExitStandby)
    STATE_MAP_ENTRY_ALL_EX(&Startup, 0, &EntryStartup, 0)
    STATE_MAP_ENTRY_ALL_EX(&StartupManual, 0, &EntryStartupManual, 0)
    STATE_MAP_ENTRY_ALL_EX(&Enabled, 0, 0, &ExitEnabled)
    STATE_MAP_ENTRY_ALL_EX(&EnabledManual, 0, 0, 0)
    STATE_MAP_ENTRY_ALL_EX(&Disabled, 0, 0, &ExitDisabled)
    STATE_MAP_ENTRY_ALL_EX(&Shutdown, 0, 0, 0)
    STATE_MAP_ENTRY_ALL_EX(&ResetCan, 0, 0, 0)
    STATE_MAP_ENTRY_ALL_EX(&Intermediate, 0, 0, 0)
    END_STATE_MAP_EX

    std::string m_current_state;
    ros::Timer m_publish_timer;
    static constexpr double TIMER = 10.0;

    void timerCallback(const ros::TimerEvent &event);

    bool m_plc_software_error_printed = false;

public:
    friend std::ostream &operator<<(std::ostream &os, const PLCStateMachine::States &obj);
};

#endif
