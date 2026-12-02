#ifndef DS402_NODE_H_
#define DS402_NODE_H_

#include "canopen/status_word_handler.h"
#include "device.h"
#include "nmt.h"
#include "core.h"
#include "utility/cast_value.h"
#include "utility/typedefs.h"
#include <ros/ros.h>
#include "canopen/heartbeat_consumer.h"
#include "canopen/map_pdo.h"
#include "canopen/state.h"
#include "motion_profiles/motion_profiles.h"
#include "linak/linak_state.h"
#include "nexus_action_service_definition/TestSoftwareErrorAction.h"
#include "nexus_action_service_definition/errorReport.h"
#include "actionlib/server/simple_action_server.h"
#include "nexus_action_service_definition/amcErrorCode.h"

class MotorDriver;
class DS402Driver;
class AMCDriver;
class SEVCONDriver;
class LINAKDriver;

class MotorNode
{
    public:
        MotorNode(kaco::Core& core, uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, std::string);        
        bool setObject(const std::string& name, double& v);
        bool getObject(const std::string& name, double& v) const;
        bool getObject(const std::string& name, std::string& v) const;

        std::shared_ptr<kaco::Device> getDevice() const;
        
        void setErrorMessage(std::string technical_message, 
                                std::string summary_message,
                                std::string recommended_action);
        void setSoftwareError(bool val);
   
        uint8_t get_id() const { return m_id; }
        virtual void initialize() = 0;
        virtual void setup_pdos() = 0;
        
        virtual void bringUpProfile() = 0;
        void bringDownProfile() ;

        std::shared_ptr<MotionProfile> getMotionProfile() const { assert(m_motion_profile != nullptr) ; return m_motion_profile; };

        bool haltDevice(bool h){
            m_halted = h;
            if (m_motion_profile != nullptr)
            {
                m_motion_profile->enable(!h);
            }
        }

        template<typename T>
        void waitForErrorState(T& instance, void(T::*method)(const nexus_action_service_definition::errorReport&, uint8_t), uint8_t node_key);
        std::string m_node_type;
        void setSoftwareErrorReturn( bool v);
        //void testSoftwareErrorCB(const nexus_action_service_definition::TestSoftwareErrorGoalConstPtr &goal);

    protected:
        kaco::Core& m_core;
        uint8_t m_id;
        ros::NodeHandle& m_nh;
        ros::NodeHandle& m_pnh;
        std::shared_ptr<kaco::Device> m_device;
        bool m_initialized;

        nexus_action_service_definition::errorReport m_error_report;
    
        std::atomic_bool m_software_error_state;
        std::atomic_bool m_return_from_sw_error_check = false;
        std::condition_variable m_software_error_cv;
        std::mutex m_software_error_mutex;

        double m_loop_rate;

        bool m_error_state = false;
        bool m_halted = false;

        std::shared_ptr<MotionProfile> m_motion_profile;

};

class DS402Node : public MotorNode
{
    public:
        DS402Node(kaco::Core& core ,  uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, std::string);
        virtual ~DS402Node();
    
        void device_alive_callback() ;
    
        bool unregister_alive();
        void process_state(const kaco::Value& value);
        int operation_enable();
        int operation_disable();
        bool wait_for_valid_state() const;

        bool m_mode_initialized = false;
        
        State402::InternalState getState() const;
        std::shared_ptr<StatusWordHandler> getStatusHandler() const;
        
        virtual void operationEnableFailHandle(std::string&) = 0;
        virtual bool start_device(const std::string& eds_path, std::string&) = 0;
        virtual void setup_pdos() = 0;
        
        bool wait_for_switch_on_disabled() const;
        bool setupHeartbeatConsumer(uint16_t time);

        std::atomic_bool m_operation_enabled;
        
        void initialize();

        bool hasStarted()const {return m_has_started;}
        void setStarted(bool v){ m_has_started = v; }
        bool m_has_started = false;

        std::atomic_bool m_alive;
        std::condition_variable m_alive_cond;
        std::mutex m_alive_mutex;

    protected:

        bool m_disabling;

        std::atomic_bool m_error_thread_boolean;
        std::thread m_error_thread;

    private:
        std::shared_ptr<HeartBeatConsumer> m_heartbeat;
        std::shared_ptr<StatusWordHandler> m_statuswordhandler;
        kaco::NMT::DeviceAliveCallback m_device_alive_callback_functional;
        
};

class AMCNode : public DS402Node
{
    public:
        AMCNode(kaco::Core& core ,  uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, const double&, const bool&, const double&);
        ~AMCNode();
        
        bool start_device(const std::string& eds_path, std::string&);
        void setup_pdos();
     
        void readErrorsViaSDO(std::string&) const;

        void operationEnableFailHandle(std::string&);

        bool m_read_encoder_health;
        bool m_read_sin_cos_levels;

        std::thread m_encoder_health_value_thread;
        std::thread m_encoder_sin_cos_value_thread;
        std::atomic<bool> m_encoder_health_value_thread_boolean;
        std::atomic_bool m_encoder_sin_cos_value_thread_boolean;

        double m_encoder_health_window;
        bool m_disable_position_following_error;
        
        void encoderHealthThread(double) ;
        void encoderSinCosThread(double) ;
        double readEncoderHealth() const ;
        double readSinValue() const ;
        double readCosValue() const ;
        
        std::condition_variable m_thread_cond;
        std::mutex m_thread_mutex;

        std::condition_variable m_sin_cos_thread_cond;
        std::mutex m_sin_cos_thread_mutex;
        
        void bringUpProfile();

        ros::ServiceServer m_amc_error_code_service;
        bool errorCodeCB(nexus_action_service_definition::amcErrorCode::Request &rqt, nexus_action_service_definition::amcErrorCode::Response &resp);

    private:
        
        void drive_protection_status(const kaco::Value& value) const;
        void system_protection_status(const kaco::Value& value) const;
        void system_status_2(const kaco::Value& value) const;
        void system_status_3(const kaco::Value& value) const;

        ros::Publisher m_encoder_health_publisher;
        ros::Publisher m_encoder_cos_value_publisher;
        ros::Publisher m_encoder_sin_value_publisher;

        double m_gear; 
        bool m_polarity; 
        double m_homing_value;

};

class SEVCONNode : public DS402Node
{
public:
    SEVCONNode(kaco::Core &core, uint8_t node_id, ros::NodeHandle &nh, ros::NodeHandle &pnh, const double &loop_rate, const double &gear_ratio, bool polarity);
    ~SEVCONNode();

    bool start_device(const std::string &eds_path, std::string &);
    void setup_pdos();
    void login();

    void disengageBrake();
    void getVelocity(double &) const;
    void operationEnableFailHandle(std::string &);

    void bringUpProfile();

private:
    void emcy_received_callback(const std::vector<uint8_t> &value) const;
    double m_gear_ratio;
    bool m_polarity;
};

class LINAKNode : public MotorNode
{
    public:
        LINAKNode(kaco::Core& core, uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, bool polarity, const double& max_stroke, bool height_actuator, std::string);

        ~LINAKNode();
        void start_device(const std::string& eds_path, LINAKDriver& driver);
        void setup_pdos();
        
        bool isHomed() const;
        
        void initialize();
        void error_code_callback(const kaco::Value& value);
        void status_flags_callback(const kaco::Value& value);
        void current_callback(const kaco::Value& value);
        void position_callback(const kaco::Value& value);
        
        void emcy_received_callback(const std::vector<uint8_t>& value);

        void runOut() const;
        void runIn() const;

        void bringUpProfile();
        void operationToggle(bool);

    private:

        uint8_t m_error_code;
        bool m_polarity;
        double m_max_stroke;
        bool m_height_actuator;

        bool m_running_in = false;
        bool m_running_out = false;

        std::mutex m_error_code_mutex;
        std::atomic_bool m_monitor_error_code_boolean;
    
        LINAKState m_linak_state;

        ros::Publisher m_current_publisher;

        
};

#endif // NODE_H_
