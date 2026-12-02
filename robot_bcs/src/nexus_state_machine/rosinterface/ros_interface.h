#ifndef ROS_INTERFACE_H_
#define ROS_INTERFACE_H_
#include <ros/ros.h>
#include <optional>
#include <actionlib/client/simple_action_client.h>
#include <actionlib/client/terminal_state.h>

#include <nexus_action_service_definition/AMCReadAndFilterAction.h>

#include <nexus_action_service_definition/controlMotorGroupAction.h>

#include <nexus_action_service_definition/haltNodeGroupAction.h>
#include <nexus_action_service_definition/killNodeGroupAction.h>

#include <nexus_action_service_definition/HomeAction.h>

#include <std_msgs/UInt16.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>

#include <std_srvs/SetBool.h>

#include <nexus_pause_control/PauseAction.h>
#include <nexus_pause_control/PauseGoal.h>

#include <nexus_action_service_definition/readPLCRegister.h>
#include <nexus_action_service_definition/writePLCRegister.h>
#include <nexus_action_service_definition/enableSlowCANDevices.h>

#include <nexus_action_service_definition/softwareErrorAction.h>
#include <nexus_action_service_definition/softwareErrorResult.h>
#include <nexus_delta_setter/setDeltaActivity.h>
#include <nexus_delta_setter/setDeltaActivityRequest.h>
#include <nexus_delta_setter/setDeltaActivityResponse.h>

#include <actionlib/client/simple_action_client.h>
#include <actionlib/server/simple_action_server.h>
#include "modbus_interface.h"

class ROSInterface
{
public:
    ROSInterface(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~ROSInterface();

    bool amcEnable();
    bool sevconEnable();

    bool amcStart();
    bool sevconStart();

    bool readAndFilter();
    bool initializeBrakeService();

    bool initializeAllAMC();
    bool initializeAllSEVCON();
    bool initializeHeightLINAK();
    bool initializeSteeringLINAK();

    bool sevconBringUpControllers();
    bool amcBringUpControllers();
    bool steeringLINAKBringUpControllers();
    bool heightLINAKBringUpControllers();

    bool executeAction(const std::string &group, const std::string &action, const std::string &client_type, const std::string &error_msg);

    void publishBatteryVoltage(const double &);
    void publishCurrents(uint16_t, uint16_t, uint16_t, uint16_t);

    void publishFrontLidar(bool);
    void publishRearLidar(bool);
    
    void publishLightState(bool);

    bool readPLCRegisterCB(nexus_action_service_definition::readPLCRegister::Request &rqt, nexus_action_service_definition::readPLCRegister::Response &rsp);
    bool writePLCRegisterCB(nexus_action_service_definition::writePLCRegister::Request &rqt, nexus_action_service_definition::writePLCRegister::Response &rsp);
    bool eStopService(std_srvs::SetBool::Request &rqt, std_srvs::SetBool::Response &rsp);

    bool enableSlowCANDevicesCB(nexus_action_service_definition::enableSlowCANDevices::Request &rqt, nexus_action_service_definition::enableSlowCANDevices::Response &rsp);

    void initializeROS();

    bool disableAMC();
    bool disableSEVCON();
    bool disableHEIGHTLINAK();
    bool disableSTEERINGLINAK();

    bool homeDeltas();

    ros::ServiceServer m_critical_error_server;
    std::optional<ros::ServiceServer> m_virtual_start_server;
    ros::ServiceServer m_clear_error_server;

    ros::ServiceServer m_shutdown_robot_server;
    ros::ServiceServer m_enable_delta_server;

    ros::ServiceServer m_turn_on_lights_server;

    ros::ServiceServer m_enable_compressor_server;

    ros::ServiceServer m_contactor_engage;

    ros::NodeHandle &retrievePublicHandle();
    ros::NodeHandle &retrievePrivateHandle();

    ros::ServiceServer m_read_plc_register_service;
    ros::ServiceServer m_write_plc_register_service;

    ros::ServiceServer m_enable_slow_can_devices_service;

    ros::ServiceServer m_delta_brakes_service;
    ros::ServiceServer m_e_stop_service;

    ros::ServiceServer m_delta_left_brakes_service;
    ros::ServiceServer m_delta_mid_brakes_service;
    ros::ServiceServer m_delta_right_brakes_service;

    ros::Publisher m_software_error_publisher;

    ros::ServiceClient m_delta_setter_client;
    ros::ServiceClient m_sync_toggle_bcs_client;
    ros::ServiceClient m_sync_toggle_rcs_client;

    bool m_using_amc;
    bool m_using_steering_linak;
    bool m_using_sevcon;
    bool m_using_height_linak;

    bool m_delta_left_active;
    bool m_delta_mid_active;
    bool m_delta_right_active;

    bool m_delta_left_parameter_value;
    bool m_delta_mid_parameter_value;
    bool m_delta_right_parameter_value;

    bool m_enable_air_compressor;
    bool m_enable_pause_client;
    bool m_turn_on_lights;
    bool m_initialize_can;

    bool m_read_and_filter;

    double m_voltage_threshold;
    bool m_ignore_battery_level;

    std::unique_ptr<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>> m_pause_robot_client;

    std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::haltNodeGroupAction>> m_halt_action_bcs_client;
    std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::killNodeGroupAction>> m_kill_action_bcs_client;

    std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::haltNodeGroupAction>> m_halt_action_rcs_client;
    std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::killNodeGroupAction>> m_kill_action_rcs_client;

    std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::HomeAction>> m_home_client;
    
    nexus_action_service_definition::softwareErrorResult m_software_error_result;
    std::unique_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::softwareErrorAction>> m_software_error_server;

    bool m_enable_amc = true;
    bool m_bringup_trajectory_controllers = true;
    bool m_disengage_delta_brakes = true;
    ros::Publisher state_pub_;
    ros::Publisher lights_pub_;
    bool m_auto_start;

    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;

private:
    ros::Publisher m_publish_battery_voltage;

    ros::Publisher m_current_67_pub;
    ros::Publisher m_current_69_pub;
    ros::Publisher m_current_71_pub;
    ros::Publisher m_current_73_pub;

    ros::Publisher front_lidar_pub;
    ros::Publisher rear_lidar_pub;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::controlMotorGroupAction>> m_motor_group_control_rcs_client_;
    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::controlMotorGroupAction>> m_motor_group_control_bcs_client_;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::AMCReadAndFilterAction>> m_amc_read_and_filter_client_;
};

#endif
