#include "frontend/pid_configurator.h"
#include <thread>
#include <chrono>
#include <ros/console.h>

/*
2034.01h Torque Current Loop Proportional Gain //Current Section / Torque_Loop_Proportional_Gain
2034.02h Torque Current Loop Integral Gain //Current Section / Torque_Loop_Integral_Gain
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

PIDConfigurator::PIDConfigurator(ros::NodeHandle &nh) : m_nh(nh)
{
    ros::NodeHandle dd_nh("~/pidconfigurator");
    ddr = std::make_shared<ddynamic_reconfigure::DDynamicReconfigure>(dd_nh);
}

PIDConfigurator::~PIDConfigurator()
{
}

void PIDConfigurator::registerDevice(std::shared_ptr<kaco::Device> device)
{
    m_devices.push_back(device);
    TunableObjects tunable;
    m_tunables.push_back(tunable);

    LimitObjects limits;
    m_limits.push_back(limits);
    retreiveValues();
}

void PIDConfigurator::retreiveValues()
{
    ROS_INFO_STREAM("[PIDConfigurator]: retreiving values for " << m_tunables.size() << " controllers ");

    for (size_t i = 0; i < m_tunables.size(); i++)
    {

        assert(m_devices[i] != nullptr);
        m_tunables[i].torque_loop_proportional_gain = int16_t(m_devices[i]->get_entry("current_section/torque_loop_proportional_gain"));
        m_tunables[i].torque_loop_integral_gain = int16_t(m_devices[i]->get_entry("current_section/torque_loop_integral_gain"));
        m_tunables[i].velocity_loop_proportinal_gain = int32_t(m_devices[i]->get_entry("velocity_section/proportional_gain"));
        m_tunables[i].velocity_loop_integral_gain = int32_t(m_devices[i]->get_entry("velocity_section/integral_gain"));
        m_tunables[i].velocity_loop_derivative_gain = int32_t(m_devices[i]->get_entry("velocity_section/derivative_gain"));
        m_tunables[i].velocity_loop_acceleration_feed_forward_gain = int32_t(m_devices[i]->get_entry("velocity_section/acceleration_feed_forward_gain"));
        m_tunables[i].velocity_loop_integrator_decay_rate = int32_t(m_devices[i]->get_entry("velocity_section/integrator_decay_rate"));
        m_tunables[i].position_loop_proportional_gain = int32_t(m_devices[i]->get_entry("position_section/proportional_gain"));
        m_tunables[i].position_loop_integral_gain = int32_t(m_devices[i]->get_entry("position_section/integral_gain"));
        m_tunables[i].position_loop_derivative_gain = int32_t(m_devices[i]->get_entry("position_section/derivative_gain"));
        m_tunables[i].position_loop_velocity_feedforward_gain = int32_t(m_devices[i]->get_entry("position_section/velocity_feed_forward_gain"));
        m_tunables[i].position_loop_acceleration_feedforward_gain = int32_t(m_devices[i]->get_entry("position_section/acceleration_feed_forward_gain"));
        m_tunables[i].position_loop_integrator_decay_rate = int32_t(m_devices[i]->get_entry("position_section/integrator_decay_rate"));
    }

    printTunables();
}

void PIDConfigurator::setAll()
{

    for (size_t i = 0; i < m_tunables.size(); i++)
    {
        setEntry<int16_t>("current_section/torque_loop_proportional_gain", (int16_t)m_tunables[i].torque_loop_proportional_gain, i);
        setEntry<int16_t>("current_section/torque_loop_integral_gain", (int16_t)m_tunables[i].torque_loop_integral_gain, i);
        setEntry<int32_t>("velocity_section/proportional_gain", m_tunables[i].velocity_loop_proportinal_gain, i);
        setEntry<int32_t>("velocity_section/integral_gain", m_tunables[i].velocity_loop_integral_gain, i);
        setEntry<int32_t>("velocity_section/derivative_gain", m_tunables[i].velocity_loop_derivative_gain, i);
        setEntry<int32_t>("velocity_section/acceleration_feed_forward_gain", m_tunables[i].velocity_loop_acceleration_feed_forward_gain, i);
        setEntry<int32_t>("velocity_section/integrator_decay_rate", m_tunables[i].velocity_loop_integrator_decay_rate, i);
        setEntry<int32_t>("position_section/proportional_gain", m_tunables[i].position_loop_proportional_gain, i);
        setEntry<int32_t>("position_section/integral_gain", m_tunables[i].position_loop_integral_gain, i);
        setEntry<int32_t>("position_section/derivative_gain", m_tunables[i].position_loop_derivative_gain, i);
        setEntry<int32_t>("position_section/velocity_feed_forward_gain", m_tunables[i].position_loop_velocity_feedforward_gain, i);
        setEntry<int32_t>("position_section/acceleration_feed_forward_gain", m_tunables[i].position_loop_acceleration_feedforward_gain, i);
        setEntry<int32_t>("position_section/integrator_decay_rate", m_tunables[i].position_loop_integrator_decay_rate, i);
    }
    printTunables();
}

template <typename T>
void PIDConfigurator::setEntry(std::string entry_name, T val, const int devices_index)
{
    m_devices[devices_index]->set_entry(entry_name, kaco::Value(val));
}

void PIDConfigurator::printTunables()
{
    for (size_t i = 0; i < m_tunables.size(); i++)
    {

        ROS_INFO_STREAM("Devices: " << i);
        ROS_INFO_STREAM("current_section/torque_loop_proportional_gain: " << m_tunables[i].torque_loop_proportional_gain);
        ROS_INFO_STREAM("current_section/torque_loop_integral_gain: " << m_tunables[i].torque_loop_integral_gain);
        ROS_INFO_STREAM("velocity_section/proportional_gain: " << m_tunables[i].velocity_loop_proportinal_gain);
        ROS_INFO_STREAM("velocity_section/integral_gain: " << m_tunables[i].velocity_loop_integral_gain);
        ROS_INFO_STREAM("velocity_section/derivative_gain: " << m_tunables[i].velocity_loop_derivative_gain);
        ROS_INFO_STREAM("velocity_section/acceleration_feed_forward_gain: " << m_tunables[i].velocity_loop_acceleration_feed_forward_gain);
        ROS_INFO_STREAM("velocity_section/integrator_decay_rate: " << m_tunables[i].velocity_loop_integrator_decay_rate);
        ROS_INFO_STREAM("position_section/proportional_gain: " << m_tunables[i].position_loop_proportional_gain);
        ROS_INFO_STREAM("position_section/integral_gain: " << m_tunables[i].position_loop_integral_gain);
        ROS_INFO_STREAM("position_section/derivative_gain: " << m_tunables[i].position_loop_derivative_gain);
        ROS_INFO_STREAM("position_section/velocity_feed_forward_gain: " << m_tunables[i].position_loop_velocity_feedforward_gain);
        ROS_INFO_STREAM("position_section/acceleration_feed_forward_gain: " << m_tunables[i].position_loop_acceleration_feedforward_gain);
        ROS_INFO_STREAM("position_section/integrator_decay_rate: " << m_tunables[i].position_loop_integrator_decay_rate);
    }
}

template <typename T>
void checkAndModify(T value, std::vector<T> &limits)
{
    assert(limits[0] < limits[1]);
    while (value < limits[0])
    {
        ROS_WARN("value %d is le min %d", value, limits[0]);
        limits[0] -= value;
    }

    while (value > limits[1])
    {

        ROS_WARN("value %d is ge max %d", value, limits[1]);
        limits[1] += value;
    }
}

template <typename T>
void PIDConfigurator::checkAndRegister(T &val, std::vector<T> &limits, std::string name)
{
    checkAndModify<T>(val, limits);
    ddr->registerVariable<int32_t>(name,
                                   val,
                                   boost::bind(&PIDConfigurator::callback<int32_t>,
                                               this,
                                               boost::ref(val),
                                               _1),
                                   name, limits[0], limits[1]);
}

void PIDConfigurator::setupReconfigure()
{

    for (size_t i = 0; i < m_tunables.size(); i++)
    {

        std::string postfix = std::to_string(i);

        checkAndRegister<int32_t>(m_tunables[i].torque_loop_proportional_gain, m_limits[i].torque_loop_proportional_gain, "current_section/proportional_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].torque_loop_integral_gain, m_limits[i].torque_loop_integral_gain, "current_section/integral_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].velocity_loop_proportinal_gain, m_limits[i].velocity_loop_proportinal_gain, "velocity_section/proportional_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].velocity_loop_integral_gain, m_limits[i].velocity_loop_integral_gain, "velocity_section/integral_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].velocity_loop_derivative_gain, m_limits[i].velocity_loop_derivative_gain, "velocity_section/derivative_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].velocity_loop_acceleration_feed_forward_gain, m_limits[i].velocity_loop_acceleration_feed_forward_gain, "velocity_section/acceleration_feed_forward_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].velocity_loop_integrator_decay_rate, m_limits[i].velocity_loop_integrator_decay_rate, "velocity_section/integrator_decay_rate/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].position_loop_proportional_gain, m_limits[i].position_loop_proportional_gain, "position_section/proportional_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].position_loop_integral_gain, m_limits[i].position_loop_integral_gain, "position_section/integral_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].position_loop_derivative_gain, m_limits[i].position_loop_derivative_gain, "position_section/derivative_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].position_loop_velocity_feedforward_gain, m_limits[i].position_loop_velocity_feedforward_gain, "position_section/velocity_feed_forward_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].position_loop_acceleration_feedforward_gain, m_limits[i].position_loop_acceleration_feedforward_gain, "position_section/acceleration_feed_forward_gain/" + postfix);
        checkAndRegister<int32_t>(m_tunables[i].position_loop_integrator_decay_rate, m_limits[i].position_loop_integrator_decay_rate, "position_section/acceleration_feed_forward_gain/" + postfix);
    }

    ddr->publishServicesTopics();
}

template <typename T>
void PIDConfigurator::callback(T &object, T val)
{
    object = val;
    setAll();
}
