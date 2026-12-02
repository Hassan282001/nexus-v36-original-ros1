#include "motion_profiles/motion_profiles.h"

void DegreeToRad(const double &degree, double &rad)
{
    rad = degree * 0.01745329251; // M_PI/ 180;
}

ProfilePositionLinak::ProfilePositionLinak(ros::NodeHandle &nh, ros::NodeHandle &pnh, std::shared_ptr<kaco::Device> device, const double &loop_rate, bool polarity, const double &max_stroke, bool height_actuator)
    : MotionProfile(nh, pnh, device, loop_rate), m_polarity(polarity), m_max_stroke(max_stroke), m_height_actuator(height_actuator)
{
}

ProfilePositionLinak::~ProfilePositionLinak()
{
    bringDown();
}

void ProfilePositionLinak::bringDown()
{

    m_retreive_threads_boolean = false;

    if (m_position_retreive_thread.joinable())
        m_position_retreive_thread.join();

    m_bridge->remove_retreiver("actuator_status/position");
}

void ProfilePositionLinak::bringUp()
{

    std::string topic_prefix = getTopicPrefix(m_pnh, m_device->get_node_id());

    std::string target_sub_topic = topic_prefix + "/command";
    std::string position_pub_topic = topic_prefix + "/feedback";

    if (m_height_actuator)
    {
        m_target_subscriber = m_nh.subscribe(target_sub_topic, 1, &ProfilePositionLinak::height_callback, this);

        target_sub_topic = topic_prefix + "/differential_command";
        m_differential_target_subscriber = m_nh.subscribe(target_sub_topic, 1, &ProfilePositionLinak::differential_height_callback, this);
    }

    m_height_min_limit = m_pnh.param<double>("height_min_limit", 0.0);

    m_position_publisher = m_nh.advertise<std_msgs::Float64>(position_pub_topic, 1);
    m_mm_publisher = m_nh.advertise<std_msgs::Float64>(position_pub_topic + "/mm", 1);

    m_position_vector.clear();
    m_p_actual_retreiver = std::make_shared<kaco::EntryRetreiver>(m_device, "actuator_status/position", m_position_vector, m_mutex, kaco::ReadAccessMethod::cache);
    m_bridge->add_retreiver("actuator_status/position", m_p_actual_retreiver, m_loop_rate);

    m_retreive_threads_boolean = true;

    if (m_pnh.hasParam("linak_offset_map"))
    {
        std::map<std::string, double> map_temp;
        m_pnh.getParam("linak_offset_map", map_temp);

        std::map<std::string, double>::const_iterator mt_it = map_temp.begin();
        while (mt_it != map_temp.end())
        {
            if ((*mt_it).first == topic_prefix)
            {
                m_offset = mt_it->second;
            }
            ++mt_it;
        }
    }

    m_position_retreive_thread = std::thread(&ProfilePositionLinak::retreivePositionData, this);
    m_retreive_position_data = false;
    m_position_lost = false;
}

double ProfilePositionLinak::getCurrentMM()
{
    std::lock_guard<std::mutex> lock(mm_position_mutex);
    return m_mm_actual_value;
}

bool ProfilePositionLinak::feedbackAvailable()
{
    return (!m_position_lost && m_retreive_position_data);
}

void ProfilePositionLinak::setOffset(double v)
{
    m_offset = v;
}

void ProfilePositionLinak::retreivePositionData()
{

    ros::Rate rate(m_loop_rate);
    while (ros::ok())
    {

        if (!m_retreive_threads_boolean)
            return;

        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_position_vector.size())
            {
                if (m_position_vector.size() > 1)
                {
                    throw std::logic_error("[ProfilePositionLinak::retreivePositionData]: size should never be greater than 1 here.");
                }
                m_linak_position_data = std::make_optional<uint16_t>(uint16_t(m_position_vector.back()));
            }
            else
            {
                m_linak_position_data.reset();
            }
        }

        if (m_linak_position_data.has_value())
        {

            if ((*m_linak_position_data) == 65024)
            {
                m_position_lost = true;
            }
            else
            {
                m_position_lost = false;

                std_msgs::Float64 msg;
                std_msgs::Float64 msg_mm;
                {
                    std::lock_guard<std::mutex> lock(mm_position_mutex);
                    m_mm_actual_value = double((*m_linak_position_data)) * 0.1;
                    msg_mm.data = m_mm_actual_value;
                }

                m_mm_publisher.publish(msg_mm);

                if (!m_height_actuator)
                {
                    m_position_actual_value = 0.3009 * m_mm_actual_value - 19.874;
                    double rad;
                    DegreeToRad(m_position_actual_value, rad);
                    if (!m_polarity)
                        rad *= -1;
                    rad += m_offset;
                    msg.data = rad;
                    m_position_publisher.publish(msg);
                }
            }

            m_retreive_position_data = true;
        }

        rate.sleep();
    }
}

void ProfilePositionLinak::enable(bool enable)
{
    m_enabled = enable;
}

void ProfilePositionLinak::setIsHoming(bool home)
{
    m_is_homing = home;
}

bool ProfilePositionLinak::isHomed()
{
    return !m_is_homing;
}

void ProfilePositionLinak::run_in()
{
    // if (!m_enabled) return;
    ROS_INFO("running in");

    uint16_t command = 64258;
    m_device->set_entry("actuator_command/position", kaco::Value(command), kaco::WriteAccessMethod::pdo);
}

void ProfilePositionLinak::run_out()
{
    // if (!m_enabled) return;
    ROS_INFO("running out");

    uint16_t command = 64257;
    m_device->set_entry("actuator_command/position", kaco::Value(command), kaco::WriteAccessMethod::pdo);
}

void ProfilePositionLinak::stop()
{
    uint16_t command = 64259;
    m_device->set_entry("actuator_command/position", kaco::Value(command), kaco::WriteAccessMethod::pdo);
}

void ProfilePositionLinak::run_out_recovery()
{
    if (!m_enabled)
        return;
    uint16_t command = 64260;
    m_device->set_entry("actuator_command/position", kaco::Value(command), kaco::WriteAccessMethod::pdo);
}

void ProfilePositionLinak::run_in_recovery()
{
    if (!m_enabled)
        return;
    uint16_t command = 64261;
    m_device->set_entry("actuator_command/position", kaco::Value(command), kaco::WriteAccessMethod::pdo);
}

void ProfilePositionLinak::convertToMM(double degree, double &mm_command)
{
    if (!m_polarity)
        mm_command = 3.3237 * -1 * degree + 66.055;
    else
        mm_command = 3.3237 * degree + 66.055;
}

void ProfilePositionLinak::height_callback(const std_msgs::Float64 &msg)
{
    if (!m_enabled)
    {
        ROS_WARN("[ProfilePositionLinak]: WARN: Not enabled!");
        return;
    }

    if (!m_retreive_position_data)
    {
        ROS_WARN("[ProfilePositionLinak]: WARN: Have not received position data!");
        return;
    }

    if (m_height_actuator && (msg.data < m_height_min_limit))
    {
        ROS_WARN("[ProfilePositionLinak]: WARN: Command breaches minimum limit!");
        return;
    }
    double bit_command = round(msg.data / 0.1);

    uint16_t command = (uint16_t)bit_command;
    writeCommand(command);
}

void ProfilePositionLinak::differential_height_callback(const std_msgs::Float64 &msg)
{
    if (!m_enabled)
    {
        ROS_WARN("[ProfilePositionLinak]: WARN: Not enabled!");
        return;
    }

    if (!m_retreive_position_data)
    {
        ROS_WARN("[ProfilePositionLinak]: WARN: Have not received position data!");
        return;
    }

    double mm_command = m_mm_actual_value + msg.data;
    if (m_height_actuator && (mm_command < m_height_min_limit))
    {
        ROS_WARN("[ProfilePositionLinak]: WARN: Command breaches minimum limit!");
        return;
    }
    double bit_command = round(mm_command / 0.1);

    uint16_t command = (uint16_t)bit_command;

    writeCommand(command);
}

void ProfilePositionLinak::writeCommand(uint16_t command)
{

    if (!m_enabled)
    {
        ROS_WARN("[ProfilePositionLinak::writeCommand]: WARN: Not enabled!");
        return;
    }

    if (command == 64256)
    {
        ROS_ERROR("[ProfilePositionLinak::writeCommand]: command requested is invalid: equivalent to clear error register");
        return;
    }
    else if (command == 64257)
    {
        ROS_ERROR("[ProfilePositionLinak::writeCommand]: command equivalent to run out");
        return;
    }
    else if (command == 64258)
    {
        ROS_ERROR("[ProfilePositionLinak::writeCommand]: WARN: command equivalent to run in");
        return;
    }
    else if (command == 64259)
    {
        ROS_ERROR("[ProfilePositionLinak::writeCommand]: WARN: command equivalent to STOP");
        return;
    }
    else if (command == 64260)
    {
        ROS_ERROR("[ProfilePositionLinak::writeCommand]: WARN: command equivalent to run out (recovery)");
        return;
    }
    else if (command == 64261)
    {
        ROS_ERROR("[ProfilePositionLinak::writeCommand]: WARN: command equivalent to run in (recovery)");
        return;
    }
    else if (command >= 64262 && command <= 65535)
    {
        ROS_ERROR("[ProfilePositionLinak::writeCommand]: command requested is invalid: equivalent to 64262-65535 (out of bounds)");
        return;
    }

    m_device->set_entry("actuator_command/position", kaco::Value(command), kaco::WriteAccessMethod::pdo);
}

void ProfilePositionLinak::writeVelocity(double command)
{
    if (!m_enabled)
    {
        ROS_WARN("[ProfilePositionLinak::writeVelocity]: WARN: Not enabled!");
        return;
    }
    m_device->set_entry("actuator_command/speed", kaco::Value((uint8_t)command), kaco::WriteAccessMethod::pdo);
}
