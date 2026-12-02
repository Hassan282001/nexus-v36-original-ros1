#include "motion_profiles/motion_profiles.h"

InterpolatedPosition::InterpolatedPosition(ros::NodeHandle &nh, ros::NodeHandle &pnh, std::shared_ptr<kaco::Device> device, const double &loop_rate)
    : MotionProfile(nh, pnh, device, loop_rate)
{

    m_pnh.param<bool>("retrieve_current_data", m_retreive_currents, false);
    m_pnh.param<bool>("retrieve_dc_bus_voltage_data", m_retreive_dc_bus_voltage, false);

    m_position_vector.clear();
    m_p_actual_retreiver = std::make_shared<kaco::EntryRetreiver>(m_device, "position_actual_value", m_position_vector, m_position_mutex, kaco::ReadAccessMethod::cache);

    m_bridge->add_retreiver("position_actual_value", m_p_actual_retreiver, m_loop_rate);

    if (m_retreive_currents)
    {

        m_current_vector.clear();
        m_a_actual_retreiver = std::make_shared<kaco::EntryRetreiver>(m_device, "torque_actual_value", m_current_vector, m_current_mutex, kaco::ReadAccessMethod::sdo);
        m_bridge->add_retreiver("torque_actual_value", m_a_actual_retreiver, m_loop_rate / 10);

        std::string publish_topic = "node_" + std::to_string(m_device->get_node_id()) + "_current";
        m_current_publisher = m_nh.advertise<std_msgs::Float64>(publish_topic, 1);

        m_retreive_current_thread_boolean = true;
        m_retreive_current_thread = std::thread(&InterpolatedPosition::retreiveCurrentThread, this);
    }

    if (m_retreive_dc_bus_voltage)
    {
        m_dc_bus_voltage_vector.clear();
        m_dc_bus_voltage_actual_retreiver = std::make_shared<kaco::EntryRetreiver>(m_device, "power_bridge_values/dc_bus_voltage", m_dc_bus_voltage_vector, m_dc_bus_voltage_mutex, kaco::ReadAccessMethod::sdo);
        m_bridge->add_retreiver("power_bridge_values/dc_bus_voltage", m_dc_bus_voltage_actual_retreiver, m_loop_rate / 10);

        std::string publish_topic = "node_" + std::to_string(m_device->get_node_id()) + "_dc_bus_voltage";
        m_dc_bus_voltage_publisher = m_nh.advertise<std_msgs::Float64>(publish_topic, 1);

        m_retreive_dc_bus_voltage_thread_boolean = true;
        m_retreive_dc_bus_voltage_thread = std::thread(&InterpolatedPosition::retreiveDCBusVoltageThread, this);
    }
}

InterpolatedPosition::~InterpolatedPosition()
{
    m_retreive_current_thread_boolean = false;
    if (m_retreive_current_thread.joinable())
        m_retreive_current_thread.join();
    m_bridge->remove_retreiver("position_actual_value");
    bringDown();
}

bool InterpolatedPosition::isRetreivingCurrents()
{
    return m_retreive_currents;
}

void InterpolatedPosition::bringDown()
{

    m_byte_trajectory.clear();
    m_trajectory_index = 0;

    std::string entry_name = "interpolation_data_configuration/interpolation_data_configuration_buffer_position";
    kaco::Entry &entry = m_device->get_entry_local(entry_name);

    entry.remove_sync_changed_callback(m_id);
}

void InterpolatedPosition::bringUp()
{
    m_id = m_device->get_node_id();
    m_cob_id = 0x530 + m_id;

    std::string entry_name = "interpolation_data_configuration/interpolation_data_configuration_buffer_position";
    kaco::Entry &entry = m_device->get_entry_local(entry_name);
    auto binding = std::bind(&InterpolatedPosition::buffer_position_cb, this, std::placeholders::_1);
    entry.add_sync_changed_callback(m_id, std::move(binding));

    m_byte_trajectory.clear();
}

void InterpolatedPosition::prepare()
{
    m_byte_trajectory.clear();
    m_trajectory_index = 0;
}

void InterpolatedPosition::pushBytes(double **pvt, uint8_t sequence_number)
{

    std::vector<uint8_t> result;
    int32_t position = static_cast<int32_t>(**pvt);
    int32_t velocity = static_cast<int32_t>(**(pvt + 1));
    int32_t time = static_cast<int32_t>(**(pvt + 2));

    result.push_back(position & 0xFF);
    result.push_back((position >> 8) & 0xFF);
    result.push_back((position >> 16) & 0xFF);

    result.push_back(velocity & 0xFF);
    result.push_back((velocity >> 8) & 0xFF);
    result.push_back((velocity >> 16) & 0xFF);

    result.push_back(time);
    result.push_back(sequence_number);

    m_byte_trajectory.push_back(result);
}

void InterpolatedPosition::send_trajectory()
{

    const size_t trajectory_size = m_byte_trajectory.size();

    if (!trajectory_size)
        return;

    if (trajectory_size < max_buffer_size)
    {
        std::vector<uint8_t> end_1 = m_byte_trajectory.back();
        end_1[6] = 0x00;
        end_1[7]++;

        for (auto i : m_byte_trajectory)
        {
            if (exhaustive_debug)
            {
                for (auto j : i)
                {
                    ROS_INFO_STREAM("0x" << std::setfill('0') << std::setw(2) << std::right << std::hex << std::uppercase << (unsigned)j << ' ');
                }
                ROS_INFO_STREAM('\n');
            }

            m_device->send_custom_pdo(m_cob_id, i);
        }

        m_device->send_custom_pdo(m_cob_id, end_1);

        if (exhaustive_debug)
        {
            for (auto j : end_1)
            {
                ROS_INFO_STREAM("0x" << std::setfill('0') << std::setw(2) << std::right << std::hex << std::uppercase << (unsigned)j << ' ');
            }
            ROS_INFO_STREAM('\n');
        }
        m_trajectory_index = trajectory_size;
    }
    else
    {

        if (exhaustive_debug)
            ROS_INFO_STREAM("For " << unsigned(m_id));

        size_t i;
        for (i = 0; i < max_buffer_size; i++)
        {
            if (exhaustive_debug)
            {
                for (auto j : m_byte_trajectory[i])
                {
                    ROS_INFO_STREAM("0x" << std::setfill('0') << std::setw(2) << std::right << std::hex << std::uppercase << (unsigned)j << ' ');
                }
                ROS_INFO_STREAM('\n');
            }

            m_device->send_custom_pdo(m_cob_id, m_byte_trajectory[i]);
        }

        m_trajectory_index = i;
    }
}

void InterpolatedPosition::buffer_position_cb(const kaco::Value &value)
{

    const size_t trajectory_size = m_byte_trajectory.size();

    m_buffer_index = uint16_t(value);

    if (m_buffer_index > 0)
    {

        const size_t trajectory_remainder = trajectory_size - m_trajectory_index;
        if (trajectory_remainder == 0)
            return;

        const size_t buffer_remainder = max_buffer_size - (size_t)m_buffer_index;

        if (trajectory_remainder > buffer_remainder)
        {
            size_t i;
            if (exhaustive_debug)
                ROS_INFO_STREAM("For " << unsigned(m_id));
            for (i = m_trajectory_index; i < m_trajectory_index + buffer_remainder; i++)
            {

                if (exhaustive_debug)
                {
                    for (auto j : m_byte_trajectory[i])
                    {
                        ROS_INFO_STREAM("0x" << std::setfill('0') << std::setw(2) << std::right << std::hex << std::uppercase << (unsigned)j << ' ');
                    }
                    ROS_INFO_STREAM('\n');
                }

                m_device->send_custom_pdo(m_cob_id, m_byte_trajectory[i]);
            }

            m_trajectory_index = i;
        }
        else
        {

            std::vector<uint8_t> end_1 = m_byte_trajectory[trajectory_size - 1];
            end_1[6] = 0x00;
            end_1[7]++;

            size_t i;
            if (exhaustive_debug)
                ROS_INFO_STREAM("For " << unsigned(m_id));
            for (i = m_trajectory_index; i < trajectory_size; i++)
            {

                if (exhaustive_debug)
                {
                    for (auto j : m_byte_trajectory[i])
                    {
                        ROS_INFO_STREAM("0x" << std::setfill('0') << std::setw(2) << std::right << std::hex << std::uppercase << (unsigned)j << ' ');
                    }
                    ROS_INFO_STREAM('\n');
                }

                m_device->send_custom_pdo(m_cob_id, m_byte_trajectory[i]);
            }

            m_trajectory_index = i;

            if (exhaustive_debug)
                ROS_INFO_STREAM("For " << unsigned(m_id));
            if (exhaustive_debug)
            {
                for (auto j : end_1)
                {
                    ROS_INFO_STREAM("0x" << std::setfill('0') << std::setw(2) << std::right << std::hex << std::uppercase << (unsigned)j << ' ');
                }
                ROS_INFO_STREAM('\n');
            }

            m_device->send_custom_pdo(m_cob_id, end_1);
        }
    }
    else
    {
        ROS_ERROR_STREAM("m_buffer_index == 0 " << unsigned(m_id));
        // m_device->set_entry("interpolation_data_configuration/interpolation_data_configuration_buffer_clear", kaco::Value(uint8_t(0)));
        // ROS_INFO_STREAM("InterpolatedPosition: cleared buffer");
    }
}

bool InterpolatedPosition::getCurrentPosition(bool wait, double &v)
{

    if (wait)
    {
        ros::Rate rate(m_loop_rate);
        while (true)
        {
            {
                std::lock_guard<std::mutex> lock(m_position_mutex);
                if (m_position_vector.size())
                {
                    if (m_position_vector.size() > 1)
                    {
                        throw std::logic_error("[InterpolatedPosition::getCurrentPosition]: size should never be greater than 1 here.");
                    }

                    v = double(int32_t(m_position_vector.back()));
                    m_position_vector.erase(m_position_vector.begin());

                    return true;
                }
            }
            rate.sleep();
        }
    }
    else
    {
        std::lock_guard<std::mutex> lock(m_position_mutex);
        if (m_position_vector.size())
        {
            if (m_position_vector.size() > 1)
            {
                throw std::logic_error("[InterpolatedPosition::getCurrentPosition]: size should never be greater than 1 here.");
            }

            v = double(int32_t(m_position_vector.back()));
            m_position_vector.erase(m_position_vector.begin());

            return true;
        }
        else
        {
            return false;
        }
    }
}

void InterpolatedPosition::retreiveCurrentThread()
{
    ros::Rate rate(m_loop_rate / 10);

    while (true)
    {
        if (!m_retreive_current_thread_boolean)
            return;
        double v;
        if (getCurrentTorque(v))
        {
            v = current_conversion::driveToPhysical(v);
            std_msgs::Float64 msg;
            msg.data = v;
            m_current_publisher.publish(msg);
        }
        rate.sleep();
    }
}

void InterpolatedPosition::retreiveDCBusVoltageThread()
{
    ros::Rate rate(m_loop_rate / 10);

    while (true)
    {
        if (!m_retreive_dc_bus_voltage_thread_boolean)
            return;
        double v;
        if (getCurrentVoltage(v))
        {
            v = voltage_conversion::driveToPhysical(v);
            std_msgs::Float64 msg;
            msg.data = v;
            m_dc_bus_voltage_publisher.publish(msg);
        }
        rate.sleep();
    }
}


bool InterpolatedPosition::getCurrentVoltage(double &v)
{

    std::lock_guard<std::mutex> lock(m_dc_bus_voltage_mutex);
    if (m_dc_bus_voltage_vector.size())
    {
        if (m_dc_bus_voltage_vector.size() > 1)
        {
            throw std::logic_error("[InterpolatedPosition::getCurrentVoltage]: size should never be greater than 1 here.");
        }

        v = double(int16_t(m_dc_bus_voltage_vector.back()));
        m_dc_bus_voltage_vector.erase(m_dc_bus_voltage_vector.begin());

        return true;
    }
    else
    {
        return false;
    }
}

bool InterpolatedPosition::getCurrentTorque(double &v)
{

    std::lock_guard<std::mutex> lock(m_current_mutex);
    if (m_current_vector.size())
    {
        if (m_current_vector.size() > 1)
        {
            throw std::logic_error("[InterpolatedPosition::getCurrentTorque]: size should never be greater than 1 here.");
        }

        v = double(int16_t(m_current_vector.back()));
        m_current_vector.erase(m_current_vector.begin());

        return true;
    }
    else
    {
        return false;
    }
}
