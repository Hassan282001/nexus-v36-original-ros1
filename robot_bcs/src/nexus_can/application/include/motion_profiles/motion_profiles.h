#ifndef MOTION_PROFILES_H_
#define MOTION_PROFILES_H_

#include "ros/ros.h"
#include "ros_bridge/bridge.h"
#include "device.h"
#include "std_msgs/Float64.h"
#include "ros_bridge/get_prefix.h"
#include "value.h"
#include "nexus_action_service_definition/linakP.h"
#include "ros_bridge/get_prefix.h"
#include <math.h>
#include "utility/typedefs.h"
#include "core.h"
#include <iostream>
#include <vector>
#include <boost/chrono.hpp>
#include "canopen/status_word_handler.h"
#include "std_msgs/Float64.h"
#include "enDat21_encoder.h"
#include "message.h"
#include "current_conversion.hpp"

class MotionProfile
{
public:
    MotionProfile(ros::NodeHandle &nh, ros::NodeHandle &pnh, std::shared_ptr<kaco::Device> device, const double &loop_rate);
    virtual ~MotionProfile();
    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;
    std::shared_ptr<kaco::Device> m_device;
    double m_loop_rate;
    std::shared_ptr<kaco::Bridge> m_bridge;
    bool m_enabled = false;
    virtual void bringUp() = 0;
    virtual void bringDown() = 0;
    virtual void enable(bool) = 0;
    bool isEnabled()
    {
        return m_enabled;
    }
    uint8_t m_id;
};

class ProfileVelocity : public MotionProfile
{
public:
    ProfileVelocity(ros::NodeHandle &nh, ros::NodeHandle &pnh, std::shared_ptr<kaco::Device> device, const double &loop_rate, uint8_t gear_ratio, bool polarity);
    ~ProfileVelocity();
    void bringUp();
    void bringDown();

    void absolute_callback(const std_msgs::Float64 &);
    void retreiveVelocityData();
    void enable(bool enable)
    {
        m_enabled = enable;
        if (!m_enabled && (m_device != nullptr))
        {
            try
            {
                m_device->set_entry("Target speed", int32_t(0), kaco::WriteAccessMethod::pdo);
            }
            catch (...)
            {
                ROS_ERROR_STREAM("failed to right zero target speed");
            }
        }
    }

    void getVelocity(double &v);

private:
    uint8_t m_gear_ratio;
    bool m_polarity;

    double m_gear_ratio_d_rpm;
    double m_gear_ratio_d_rpm_inv;

    ros::Subscriber m_target_subscriber;
    ros::Publisher m_velocity_publisher;

    std::shared_ptr<kaco::EntryRetreiver> m_v_actual_retreiver;
    std::vector<kaco::Value> m_velocity_vector;
    std::optional<double> m_velocity_actual_value;
    std::optional<int32_t> m_sevcon_velocity_data;

    std::mutex m_mutex;
    std::mutex m_processed_mutex;
    
    std::thread m_velocity_retreive_thread;
    std::atomic_bool m_retreive_threads_boolean;
    std::atomic_bool m_retreive_velocity_data;
};

class ProfilePositionLinak : public MotionProfile
{
public:
    ProfilePositionLinak(ros::NodeHandle &nh, ros::NodeHandle &pnh, std::shared_ptr<kaco::Device> device, const double &loop_rate, bool polarity, const double &max_stroke, bool height_actuator);
    ~ProfilePositionLinak();

    void bringUp();
    void bringDown();

    void writeCommand(uint16_t command);
    void writeVelocity(double command);

    void height_callback(const std_msgs::Float64 &);

    void differential_height_callback(const std_msgs::Float64 &msg);

    void enable(bool);
    void setIsHoming(bool home);
    void convertToMM(double rad, double &mm_command);
    void run_in();
    void run_out();
    void stop();
    void run_out_recovery();
    bool feedbackAvailable();
    bool isHomed();
    void run_in_recovery();
    double getCurrentMM();

    void setOffset(double v);

private:
    void retreivePositionData();

    double m_max_stroke;
    std::atomic_bool m_position_lost;

    bool m_height_actuator;

    std::thread m_position_retreive_thread;
    std::atomic_bool m_retreive_threads_boolean;
    std::atomic_bool m_retreive_position_data;

    std::shared_ptr<kaco::EntryRetreiver> m_p_actual_retreiver;
    double m_offset = 0;

    double m_position_actual_value;
    double m_mm_actual_value;
    std::optional<uint16_t> m_linak_position_data;

    std::mutex m_mutex;
    std::mutex mm_position_mutex;
    std::vector<kaco::Value> m_position_vector;
    ros::Subscriber m_target_subscriber;
    ros::Subscriber m_differential_target_subscriber;
    ros::Publisher m_position_publisher;
    ros::Publisher m_mm_publisher;
    bool m_is_homing = false;
    bool m_polarity;
    bool m_height_min_limit;
};

class InterpolatedPosition : public MotionProfile
{
public:
    InterpolatedPosition(ros::NodeHandle &nh, ros::NodeHandle &pnh, std::shared_ptr<kaco::Device> device, const double &loop_rate);
    ~InterpolatedPosition();
    void send_trajectory();
    void bringUp();
    void bringDown();
    void pushBytes(double **, uint8_t);
    void prepare();
    bool isRetreivingCurrents();
    bool getCurrentPosition(bool wait, double &);
    void retreiveCurrentThread();
    void retreiveDCBusVoltageThread();
    bool getCurrentTorque(double &);
    bool getCurrentVoltage(double &v);
    
    void enable(bool b)
    {
        m_enabled = b;
    }

private:
    static const bool exhaustive_debug = false;
    const size_t max_buffer_size = 15;

    void buffer_position_cb(const kaco::Value &val);

    uint16_t m_cob_id;
    size_t m_buffer_index;
    size_t m_trajectory_index;

    std::vector<std::vector<uint8_t>> m_byte_trajectory;

    std::vector<kaco::Value> m_position_vector;
    std::shared_ptr<kaco::EntryRetreiver> m_p_actual_retreiver;
    std::mutex m_position_mutex;

    std::vector<kaco::Value> m_current_vector;
    std::vector<kaco::Value> m_dc_bus_voltage_vector;
    std::shared_ptr<kaco::EntryRetreiver> m_a_actual_retreiver;
    std::shared_ptr<kaco::EntryRetreiver> m_dc_bus_voltage_actual_retreiver;
    std::mutex m_current_mutex;
    std::mutex m_dc_bus_voltage_mutex;

    std::atomic_bool m_retreive_current_thread_boolean;
    std::atomic_bool m_retreive_dc_bus_voltage_thread_boolean;
    std::thread m_retreive_current_thread;
    std::thread m_retreive_dc_bus_voltage_thread;

    ros::Publisher m_current_publisher;
    ros::Publisher m_dc_bus_voltage_publisher;
    bool m_retreive_currents;
    bool m_retreive_dc_bus_voltage;
};

#endif