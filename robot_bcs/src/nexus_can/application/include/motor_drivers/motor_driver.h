#ifndef MOTOR_DRIVER_H_
#define MOTOR_DRIVER_H_

#include <ros/ros.h>
#include "message.h"
#include "utility/typedefs.h"
#include "master.h"
#include "utility/filter_maps.h"
#include "utility/print_map.h"
#include "motor_nodes/motor_node.h"
#include "controllers/controller_base.h"
#include "collision_avoidance.h"
#include <string>
#include <nexus_action_service_definition/softwareErrorAction.h>
#include <nexus_action_service_definition/contactorEngage.h>
#include <nexus_action_service_definition/deltaBrakes.h>

#include <actionlib/client/simple_action_client.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>

#include "motor_nodes/motor_node.h"

#include <actionlib/server/simple_action_server.h>
#include <nexus_action_service_definition/runInAction.h>
#include <nexus_action_service_definition/runOutAction.h>

#include <nexus_action_service_definition/runInAllAction.h>
#include <nexus_action_service_definition/runOutAllAction.h>
#include "controllers/trajectory_controller.h"
#include "controllers/linak_group_controller.h"

class MotorDriver
{
public:
    explicit MotorDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path);
    virtual ~MotorDriver();
    virtual bool isTrajectoryStop(uint8_t) = 0;
    virtual bool bringupControllers(std::string &error_message) = 0;
    virtual void removeGroupController(uint8_t) = 0;
    virtual bool isInGroupController(uint8_t node_id) = 0;
    virtual bool initializeFromMap(const std::string &, std::string &, std::string &, std::string &) = 0;

    bool getObject(uint8_t id, const std::string &key, double &v);

    std::shared_ptr<kaco::Device> getDevice(uint8_t id);
    bool saveObject(uint8_t nodeid);

    bool setObject(const std::string& name, uint8_t nodeid, double& v);

    void nodeNodeDeleteMonitor(uint8_t);

    bool checkHasID(uint8_t id);
    bool checkValid(uint8_t id);

    void killNode(uint8_t id);
    void haltNode(uint8_t id, bool h);
    
    void killNodes();
    void haltNodes(bool h);

    void addNode(uint8_t id, std::shared_ptr<MotorNode> node);
    void removeNode(uint8_t id);

    virtual bool disableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message) = 0;
    void handleNodeSoftwareError(const nexus_action_service_definition::errorReport& error_message, uint8_t node_key) ;

    void removeSoftwareErrorThread(uint8_t id);
    void removeDeleteNodeThread(uint8_t id);

    void resetDeleteNodeThread(uint8_t id);

protected:
    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;

    std::map<uint8_t, bool> m_nodes_to_delete;

    std::map<uint8_t, std::shared_ptr<MotorNode>> m_nodes;
    std::map<uint8_t, std::thread> m_software_error_threads;

    std::shared_ptr<kaco::Master> m_master;

    bool m_called_sw_error = false;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::softwareErrorAction>> m_software_error_client;
    boost::mutex m_node_mutex;

    std::map<uint8_t, std::thread> m_node_delete_node_thread;
    std::map<uint8_t, std::atomic<bool>> m_node_delete_node_bool;

    double m_loop_rate;
    std::string m_eds_path;

    std::mutex m_handle_software_error_mutex;

    std::map<uint8_t, std::shared_ptr<std::mutex>> m_delete_mtx;
    std::map<uint8_t, std::shared_ptr<std::condition_variable>> m_delete_cv;

};

class DS402Driver : public MotorDriver
{
public:
    explicit DS402Driver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_modes, const int_map_type &gear_map, const bool_map_type &polarity_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path);
    virtual ~DS402Driver();

    bool startNode(uint8_t id, std::string &, std::string&, std::string&, std::string&);
    bool startNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message);

    bool enableNode(uint8_t id, std::string &description);

    virtual bool enableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message) = 0;
    bool disableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message);
    bool disableNode(uint8_t id, std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message);

    virtual void initializeReconfigure() = 0;

    bool initializeFromMap(const std::string &, std::string &, std::string &, std::string &);
    bool InitializeSingle(const std::string &controller_type, uint8_t node_id);

protected:
    mode_map_type m_id_modes;

    double_map_type m_homing_map;
    int_map_type m_gear_map;
    bool_map_type m_polarity_map;
};

class AMCDriver : public DS402Driver
{
public:
    explicit AMCDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_modes, const int_map_type &gear_map, const bool_map_type &polarity_map, const std::vector<int_map_type> &trajectory_maps, const double_map_type &homing_map, const std::vector<std::string> &delta_frame_name_list, const std::vector<std::string> &delta_ee_name_list, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path, const string_map_type &);
    ~AMCDriver();
    bool initializeTrajectoryControllers(std::string &error_message);
    void startActionServers();
    bool initializeTrajectoryController(uint8_t);
    bool bringupControllers(std::string &error_message);

    bool enableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message);

    void removeGroupController(uint8_t id);

    bool getTrajectoryControllerIndex(uint8_t node_id, uint8_t &traj_index) const;

    bool isTrajectoryStop(uint8_t);

    bool disEngageBrakes(uint8_t id);
    void initializeReconfigure();
    void setupDdreconfigureParams();
    bool initializeBrakeServices(std::string &description);

    void filterMaps(uint8_t id);
    void filterAMCMaps();

    void toggleEncoderSinCosThread(bool value, uint8_t node_id);
    void toggleEncoderHealthThread(bool value, uint8_t node_id);
    void readEncoderFrequency(double value);
    void node1ReadEncoderHealth(bool value);
    void node2ReadEncoderHealth(bool value);
    void node3ReadEncoderHealth(bool value);
    void node4ReadEncoderHealth(bool value);
    void node5ReadEncoderHealth(bool value);
    void node6ReadEncoderHealth(bool value);
    void node7ReadEncoderHealth(bool value);
    void node8ReadEncoderHealth(bool value);
    void node9ReadEncoderHealth(bool value);
    void node10ReadEncoderHealth(bool value);
    void node11ReadEncoderHealth(bool value);
    void node12ReadEncoderHealth(bool value);
    void node1ReadSinCosLevel(bool value);
    void node2ReadSinCosLevel(bool value);
    void node3ReadSinCosLevel(bool value);
    void node4ReadSinCosLevel(bool value);
    void node5ReadSinCosLevel(bool value);
    void node6ReadSinCosLevel(bool value);
    void node7ReadSinCosLevel(bool value);
    void node8ReadSinCosLevel(bool value);
    void node9ReadSinCosLevel(bool value);
    void node10ReadSinCosLevel(bool value);
    void node11ReadSinCosLevel(bool value);
    void node12ReadSinCosLevel(bool value);

    bool readAndFilter(std::string &result_description, bool &delta_left, bool &delta_mid, bool &delta_right);
    bool isInExcludedList(uint8_t nodeid);
    bool isInGroupController(uint8_t node_id);

    void initializeProfiles();

private:
    std::vector<int_map_type> m_trajectory_maps;
    std::vector<bool> m_trajectory_maps_initialized;
    std::vector<std::shared_ptr<TrajectoryController>> m_trajectory_controllers;

    double m_encoder_health_window;
    double m_read_encoder_frequency;

    bool m_node_1_read_encoder_health;
    bool m_node_2_read_encoder_health;
    bool m_node_3_read_encoder_health;
    bool m_node_4_read_encoder_health;
    bool m_node_5_read_encoder_health;
    bool m_node_6_read_encoder_health;
    bool m_node_7_read_encoder_health;
    bool m_node_8_read_encoder_health;
    bool m_node_9_read_encoder_health;
    bool m_node_10_read_encoder_health;
    bool m_node_11_read_encoder_health;
    bool m_node_12_read_encoder_health;

    bool m_node_1_read_sin_cos_levels;
    bool m_node_2_read_sin_cos_levels;
    bool m_node_3_read_sin_cos_levels;
    bool m_node_4_read_sin_cos_levels;
    bool m_node_5_read_sin_cos_levels;
    bool m_node_6_read_sin_cos_levels;
    bool m_node_7_read_sin_cos_levels;
    bool m_node_8_read_sin_cos_levels;
    bool m_node_9_read_sin_cos_levels;
    bool m_node_10_read_sin_cos_levels;
    bool m_node_11_read_sin_cos_levels;
    bool m_node_12_read_sin_cos_levels;

    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> m_ddr;

    std::shared_ptr<CollisionCheck> m_collision_checker;
    std::shared_ptr<std::mutex> m_collision_mtx;
    std::vector<std::string> m_delta_frame_name_list;
    std::vector<std::string> m_delta_ee_name_list;

    string_map_type m_node_to_delta_name_map;

    std::unordered_map<std::string, std::shared_ptr<ros::ServiceClient>> m_disengage_service_map;
    string_key_bool_map_type m_brake_called_service_map;

    std::vector<uint8_t> m_nodes_to_exclude;

    std::mutex m_brake_mutex;
};

class SEVCONDriver : public DS402Driver
{
public:
    explicit SEVCONDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_modes, const int_map_type &gear_map, const bool_map_type &polarity_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path);
    ~SEVCONDriver();

    bool enableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message);

    bool isTrajectoryStop(uint8_t);
    void initializeReconfigure() {}
    void removeGroupController(uint8_t id){};
    bool setupBus(uint8_t id, std::string &);
    bool closeContactor();
    bool bringupControllers(std::string &error_message);
    bool preCharge(uint8_t id);
    void preChargeThread(uint8_t id, std::promise<bool> &&);
    bool isInGroupController(uint8_t node_id) { return false; }

    ros::ServiceClient m_contactor_service;
    void initializeProfiles();

private:
    std::map<uint8_t, std::shared_ptr<std::thread>> m_precharge_threads;
};

class LINAKDriver : public MotorDriver
{
public:
    explicit LINAKDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_map, const bool_map_type &polarity_map, const double_map_type &stroke_map, const string_key_map_type &linak_trajectory_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path);

    ~LINAKDriver();

    void initializeProfiles();

    void startDevices();

    bool initializeFromMap(const std::string &,  std::string &, std::string &, std::string &);

    void initializeHeartBeatFunction();

    void heartbeat_send_thread_function(const uint16_t consumer_heartbeat_time) const;

    void removeGroupController(uint8_t id);
    bool isInGroupController(uint8_t node_id);

    void runOut(const nexus_action_service_definition::runOutGoalConstPtr &goal);
    void runIn(const nexus_action_service_definition::runInGoalConstPtr &goal);
    void runOutOrIn(uint8_t id, bool runOut);

    void runInAll();
    void runOutAll();
    void runAll(bool runOut);

    bool isTrajectoryStop(uint8_t v) { return true; }

    bool disableNode(uint8_t);
    bool disableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message);

    void initializeAllNodes(bool height);

public:
    bool m_called_sw_error = false;
    std::atomic_bool m_node_clean_bool;
    std::thread m_node_clean_thread;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::softwareErrorAction>> m_software_error_client;

    std::atomic<bool> heartbeat_thread_bool;
    std::thread heartbeat_send_thread;

    boost::mutex m_node_mutex;

    bool m_trajectory_map_initialized = false;
    string_key_map_type m_trajectory_map;
    
    mode_map_type m_id_map;
    bool_map_type m_polarity_map;
    double_map_type m_stroke_map;
    
    std::shared_ptr<LINAKGroupController> m_trajectory_controller;
};

class LINAKSteeringDriver : public LINAKDriver
{
public:
    explicit LINAKSteeringDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_map, const bool_map_type &polarity_map, const double_map_type &stroke_map, const string_key_map_type &linak_trajectory_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path);
    ~LINAKSteeringDriver() {}
    bool bringupControllers(std::string &error_message);
};

class LINAKFrameDriver : public LINAKDriver
{
public:
    explicit LINAKFrameDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_map, const bool_map_type &polarity_map, const double_map_type &stroke_map, const string_key_map_type &linak_trajectory_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path);
    ~LINAKFrameDriver() {}
    bool bringupControllers(std::string &error_message);
};

#endif