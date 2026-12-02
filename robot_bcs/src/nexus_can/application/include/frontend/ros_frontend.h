#ifndef ROS_FRONTEND_H_
#define ROS_FRONTEND_H_

#include "motor_drivers/motor_driver.h"
#include "motor_drivers/sync_driver.h"
#include "motor_drivers/motor_driver.h"
#include <std_msgs/String.h>
#include "master.h"
#include <ros/ros.h>
#include "frontend/pid_configurator.h"
#include "frontend/ros_frontend_helpers.h"

#include <actionlib/server/simple_action_server.h>

#include <nexus_action_service_definition/AMCReadAndFilterAction.h>

#include <nexus_action_service_definition/controlMotorGroupAction.h>

#include <nexus_action_service_definition/killNodeGroupAction.h>
#include <nexus_action_service_definition/haltNodeGroupAction.h>

#include <nexus_action_service_definition/retreiveValue.h>

#include <nexus_action_service_definition/setValue.h>
#include <nexus_action_service_definition/saveValue.h>

#include <nexus_action_service_definition/runInAction.h>
#include <nexus_action_service_definition/runOutAction.h>
#include <nexus_action_service_definition/runInAllAction.h>
#include <nexus_action_service_definition/runOutAllAction.h>

class RosFrontEnd
{

public:
    RosFrontEnd(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~RosFrontEnd();
    void initialize();
    int initialize_bus();
    void readParameters();

    void readStringParam(const std::string &param_name, std::string &param_value, const std::string &default_value)
    {
        m_pnh.param<std::string>(param_name, param_value, default_value);
    }

    template <typename T>
    void readListParam(const std::string &param_name, std::vector<T> &param_list)
    {
        XmlRpc::XmlRpcValue xml_list;
        m_pnh.getParam(param_name, xml_list);
        ROS_ASSERT(xml_list.getType() == XmlRpc::XmlRpcValue::TypeArray);

        param_list.clear();
        for (int32_t i = 0; i < xml_list.size(); ++i)
        {
            ROS_ASSERT(xml_list[i].getType() == getTypeByValue<T>());
            param_list.push_back(static_cast<T>(xml_list[i]));
        }
    }

    void readControllerMap();

    void readGearMaps();

    void readPolarityMaps();

    void readProfileMap();

    void readStrokeMap();

    void readLinakTrajectoryMap();

    void readLinakFrameMap();

    void readAMCDeltaNameMap();
    void readHomingMap();
    void readAMCTrajectoryMap();

    std::vector<std::shared_ptr<kaco::Device>> get_devices(std::vector<uint8_t> ids);

    void printMaps();

private:
    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> p_ddr;

    std::shared_ptr<PIDConfigurator> configurator;

    void filterMaps();
    void filterAMCMaps();
    void filterLINAKMaps();

    // Set the baudrate of your CAN bus. Most drivers support the values
    // "1M", "500K", "125K", "100K", "50K", "20K", "10K" and "5K".
    std::string baudrate;

    void readAndFilterAMCCB(const nexus_action_service_definition::AMCReadAndFilterGoalConstPtr &goal);
    void controlMotorGroupCB(const nexus_action_service_definition::controlMotorGroupGoalConstPtr &goal);

    void killNodeGroupCB(const nexus_action_service_definition::killNodeGroupGoalConstPtr &goal);
    void haltAndKillNode(std::shared_ptr<MotorDriver> &md, uint32_t nodeId);
    void haltNode(std::shared_ptr<MotorDriver> &md, uint32_t nodeId, bool halt);
    void haltNodeGroupCB(const nexus_action_service_definition::haltNodeGroupGoalConstPtr &goal);

    bool retreiveValueServiceCB(nexus_action_service_definition::retreiveValue::Request &rqt, nexus_action_service_definition::retreiveValue::Response &resp);
    bool setValueServiceCB(nexus_action_service_definition::setValue::Request &rqt, nexus_action_service_definition::setValue::Response &resp);
    bool saveValueServiceCB(nexus_action_service_definition::saveValue::Request &rqt, nexus_action_service_definition::saveValue::Response &resp);

    void runOutCb(const nexus_action_service_definition::runOutGoalConstPtr &goal);
    void runInCb(const nexus_action_service_definition::runInGoalConstPtr &goal);
    void runInAllCb(const nexus_action_service_definition::runInAllGoalConstPtr &goal);
    void runOutAllCb(const nexus_action_service_definition::runOutAllGoalConstPtr &goal);

    void assertOverlappingids(string_key_map_type map_a, string_key_map_type map_b);

    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;
    std::map<std::string, std::shared_ptr<MotorDriver>> m_motor_map;
    std::shared_ptr<SYNCDriver> m_sync;

    std::vector<int> m_exclusion_list;
    std::vector<int> m_height_options;
    std::vector<std::string> m_delta_frame_name_list;
    std::vector<std::string> m_delta_ee_name_list;

    mode_map_type m_amc_id_modes;
    int_map_type m_amc_gear_map;
    bool_map_type m_amc_polarity_map;
    double_map_type m_amc_homing_map;
    string_map_type m_amc_delta_name_map;

    std::vector<int_map_type> m_amc_trajectory_maps;

    mode_map_type m_linak_steering_id_modes;
    bool_map_type m_linak_steering_polarity_map;
    double_map_type m_linak_steering_stroke_map;

    mode_map_type m_linak_height_id_modes;
    bool_map_type m_linak_height_polarity_map;
    double_map_type m_linak_height_stroke_map;

    string_key_map_type m_linak_trajectory_map;
    string_key_map_type m_linak_frame_map;

    mode_map_type m_sevcon_id_modes;
    int_map_type m_sevcon_gear_map;
    bool_map_type m_sevcon_polarity_map;

    controller_map_type m_controller_map;

    bool m_initialize_trajectory;

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::AMCReadAndFilterAction>> m_amc_read_and_filter_as_;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::controlMotorGroupAction>> m_control_motor_group_as_;

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::runOutAction>> m_run_out_server;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::runInAction>> m_run_in_server;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::runInAllAction>> m_run_in_all_server;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::runOutAllAction>> m_run_out_all_server;

    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::killNodeGroupAction>> m_kill_node_group_server;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::haltNodeGroupAction>> m_halt_node_group_server;

    double m_loop_rate;
    bool m_homing;

    std::shared_ptr<kaco::Master> m_master;

    ros::ServiceServer m_retreive_value_server;
    ros::ServiceServer m_set_value_server;
    ros::ServiceServer m_save_value_server;

    std::string m_amc_eds_path;
    std::string m_sevcon_eds_path;
    std::string m_linak_eds_path;

    bool m_using_amc = false;
    bool m_using_steering_linak = false;
    bool m_using_height_linak = false;
    bool m_using_sevcon = false;

    bool m_delta_left_active;
    bool m_delta_mid_active;
    bool m_delta_right_active;

    bool m_run_out;

    int m_num_trajectory_controllers;
};

template <typename T>
void filterMap(T &, uint8_t);

#endif