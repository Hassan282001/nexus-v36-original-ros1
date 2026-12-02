#include "motion_profiles/motion_profiles.h"

ProfileVelocity::ProfileVelocity(ros::NodeHandle &nh, ros::NodeHandle &pnh, std::shared_ptr<kaco::Device> device, const double &loop_rate, uint8_t gear_ratio, bool polarity)
    : MotionProfile(nh, pnh, device, loop_rate), m_gear_ratio(gear_ratio), m_polarity(polarity)
{
        m_gear_ratio_d_rpm = static_cast<double>(m_gear_ratio) / 0.104719755;
        m_gear_ratio_d_rpm_inv = 1.0 / m_gear_ratio_d_rpm;
}

ProfileVelocity::~ProfileVelocity()
{
        bringDown();
}

void ProfileVelocity::bringUp()
{
        std::string topic_prefix = getTopicPrefix(m_pnh, m_device->get_node_id());

        m_id = m_device->get_node_id();

        std::string target_sub_topic = topic_prefix + "/command";
        m_target_subscriber = m_nh.subscribe(target_sub_topic, 1, &ProfileVelocity::absolute_callback, this);

        std::string velocity_pub_topic = topic_prefix + "/feedback";
        m_velocity_publisher = m_nh.advertise<std_msgs::Float64>(velocity_pub_topic, 1);

        // m_velocity = kaco::Value(std::numeric_limits<int32_t>::max());
        m_velocity_vector.clear();
        m_v_actual_retreiver = std::make_shared<kaco::EntryRetreiver>(m_device, "Velocity", m_velocity_vector, m_mutex, kaco::ReadAccessMethod::cache);

        m_bridge->add_retreiver("Velocity", m_v_actual_retreiver, m_loop_rate);

        m_retreive_threads_boolean = true;

        m_velocity_retreive_thread = std::thread(&ProfileVelocity::retreiveVelocityData, this);
        m_retreive_velocity_data = false;
}

void ProfileVelocity::bringDown()
{

        m_retreive_threads_boolean = false;

        if (m_velocity_retreive_thread.joinable())
                m_velocity_retreive_thread.join();

        m_bridge->remove_retreiver("Velocity");

        try
        {
                m_device->set_entry("Target speed", int32_t(0), kaco::WriteAccessMethod::pdo);
        }
        catch (...)
        {
                ROS_FATAL("Failed to set target speed to zero in profilevelocity destructor");
        }
}

void ProfileVelocity::retreiveVelocityData()
{
    
    ros::Rate rate(m_loop_rate);

    while (ros::ok())
    {

        if (!m_retreive_threads_boolean)
            return;
        
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_velocity_vector.size())
            {
                if (m_velocity_vector.size() > 1)
                {
                    throw std::logic_error("[ProfilePositionLinak::retreivePositionData]: size should never be greater than 1 here.");
                }
                m_sevcon_velocity_data = std::make_optional<int32_t>(int32_t(m_velocity_vector.back()));
            }
            else
            {
                m_sevcon_velocity_data.reset();
            }
        }

        {
                std::lock_guard<std::mutex> lock(m_processed_mutex);
                if (m_sevcon_velocity_data.has_value())
                {
                        double v = double(*m_sevcon_velocity_data);

                        if (!m_polarity) v *= -1;

                        v *= m_gear_ratio_d_rpm_inv;
                        m_velocity_actual_value = std::make_optional<double>(v);
                        std_msgs::Float64 msg;
                        msg.data = v;
                        m_velocity_publisher.publish(msg);

                }
        }

        rate.sleep();

    }
}

void ProfileVelocity::getVelocity(double &v)
{
        {
                std::lock_guard<std::mutex> lock(m_processed_mutex);
                m_velocity_actual_value.reset();
        }
        ros::Rate rate(m_loop_rate);

        while (ros::ok())
        {

                {
                        std::lock_guard<std::mutex> lock(m_processed_mutex);
                        if (m_velocity_actual_value.has_value())
                        {
                                v = m_velocity_actual_value.value();
                                return;
                        }
                }

                rate.sleep();
        }
}

void ProfileVelocity::absolute_callback(const std_msgs::Float64 &rad)
{

        double target_val = rad.data * m_gear_ratio_d_rpm; // rad/s -> rpm -> gear ratio //TODO dont divide
        if (!m_polarity)
                target_val *= -1;

        if (!m_enabled)
        {
                m_device->set_entry("Target speed", int32_t(0), kaco::WriteAccessMethod::pdo);
        }
        else
        {
                m_device->set_entry("Target speed", int32_t(round(target_val)), kaco::WriteAccessMethod::pdo);
        }
        return;
}