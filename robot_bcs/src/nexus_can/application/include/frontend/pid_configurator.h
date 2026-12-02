#ifndef PID_CONFIGURATOR_H_
#define PID_CONFIGURATOR_H_
#include <ros/ros.h>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <device.h>

/*
2036.03h Velocity Loop Proportional Gain: Gain Set 0 //Velocity Section / Proportional_Gain
2036.04h Velocity Loop Integral Gain: Gain Set 0  //Velocity Section    / Integral_Gain
2036.05h Velocity Loop Derivative Gain: Gain Set 0  //Velocity Section /  Derivative_Gain
2036.06h Velocity Loop Acceleration Feed Forward Gain: Gain Set 0 //Velocity Section / Acceleration_Feed_Forward_Gain
2036.07h Velocity Loop Integrator Decay Rate    //Velocity Section / Integrator_Decay_Rate
2038.01h Position Loop Proportional Gain: Gain Set 0  // Position Section / Proportional_Gain
2038.02h Position Loop Integral Gain: Gain Set 0  // Position Section / Integral_Gain
2038.03h Position Loop Derivative Gain: Gain Set 0  // Position Section / Derivative_Gain
2038.04h Position Loop Velocity Feed Forward Gain: Gain Set 0   // Position Section / Velocity_Feed_Forward_Gain
2038.05h Position Loop Acceleration Feed Forward Gain: Gain Set 0  // Position Section / Acceleration_Feed_Forward_Gain
2038.07h Position Loop Integrator Decay Rate  // Position Section / Integrator_Decay_Rate
*/

struct TunableObjects
{
    int32_t torque_loop_proportional_gain;
    int32_t torque_loop_integral_gain;
    int32_t velocity_loop_proportinal_gain;
    int32_t velocity_loop_integral_gain;
    int32_t velocity_loop_derivative_gain;
    int32_t velocity_loop_acceleration_feed_forward_gain;
    int32_t velocity_loop_integrator_decay_rate;
    int32_t position_loop_proportional_gain;
    int32_t position_loop_integral_gain;
    int32_t position_loop_derivative_gain;
    int32_t position_loop_velocity_feedforward_gain;
    int32_t position_loop_acceleration_feedforward_gain;
    int32_t position_loop_integrator_decay_rate;
};

struct LimitObjects
{
    std::vector<int32_t> torque_loop_proportional_gain = {1, 1200};
    std::vector<int32_t> torque_loop_integral_gain = {0, 200};
    std::vector<int32_t> velocity_loop_proportinal_gain = {10000, 5000000};
    std::vector<int32_t> velocity_loop_integral_gain = {0, 20000};
    std::vector<int32_t> velocity_loop_derivative_gain = {0, 20000};
    std::vector<int32_t> velocity_loop_acceleration_feed_forward_gain = {0, 20000};
    std::vector<int32_t> velocity_loop_integrator_decay_rate = {0, 20000};
    std::vector<int32_t> position_loop_proportional_gain = {1, 2000000};
    std::vector<int32_t> position_loop_integral_gain = {0, 500000};
    std::vector<int32_t> position_loop_derivative_gain = {0, 500000};
    std::vector<int32_t> position_loop_velocity_feedforward_gain = {0, 20000};
    std::vector<int32_t> position_loop_acceleration_feedforward_gain = {0, 20000};
    std::vector<int32_t> position_loop_integrator_decay_rate = {0, 20000};
};

class PIDConfigurator
{
private:
    std::vector<std::shared_ptr<kaco::Device>> m_devices;
    std::vector<TunableObjects> m_tunables;

    std::vector<LimitObjects> m_limits;

    ros::NodeHandle &m_nh;

    template <typename T>
    void callback(T &object, T val);

    template <typename T>
    void checkAndRegister(T &val, std::vector<T> &limits, std::string name);

public:
    PIDConfigurator(ros::NodeHandle &nh);
    ~PIDConfigurator();

    void retreiveValues();
    void registerDevice(std::shared_ptr<kaco::Device> device);

    void setAll();

    template <typename T>
    void setEntry(std::string entry_name, T val, const int devices_index);

    std::vector<std::vector<double>> returnLimits();

    void printTunables();
    std::shared_ptr<ddynamic_reconfigure::DDynamicReconfigure> ddr;

    void setupReconfigure();
};

#endif