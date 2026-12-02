#include "motor_nodes/motor_node.h"
#include <bitset>
#include "amc/interpret_system_status.h"
#include "sdo_error.h"

AMCNode::AMCNode(kaco::Core& core,  uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, const double& gear, const bool& polarity, const double& homing_value) 
	: DS402Node(core, node_id, nh, pnh, loop_rate, "AMC"), m_gear(gear), m_polarity(polarity), m_homing_value(homing_value)
{ 
    
    std::string encoder_health_topic = "encoder_health_" + std::to_string(node_id);
    m_encoder_health_publisher = m_nh.advertise<std_msgs::Float64>(encoder_health_topic, 5);

    std::string encoder_sin_value_topic = "encoder_sin_value_" + std::to_string(node_id);
    m_encoder_sin_value_publisher = m_nh.advertise<std_msgs::Float64>(encoder_sin_value_topic, 5);

    std::string encoder_cos_value_topic = "encoder_cos_value_" + std::to_string(node_id);
    m_encoder_cos_value_publisher = m_nh.advertise<std_msgs::Float64>(encoder_cos_value_topic, 5);

    m_encoder_health_window = m_pnh.param("encoder_health_window", 0.5);

    m_disable_position_following_error = m_pnh.param("disable_position_following_error", true);

    m_amc_error_code_service = m_nh.advertiseService("amc_error_code_" + std::to_string(node_id), &AMCNode::errorCodeCB, this);

}

AMCNode::~AMCNode()
{

    m_error_thread_boolean = false;
    if (m_error_thread.joinable())
        m_error_thread.join();

    if (m_encoder_health_value_thread.joinable())
    {
        m_encoder_health_value_thread_boolean = false;
        m_thread_cond.notify_all();
        m_encoder_health_value_thread.join();
    }

    if (m_encoder_sin_cos_value_thread.joinable())
    {
        m_encoder_sin_cos_value_thread_boolean = false;
        m_sin_cos_thread_cond.notify_all();
        m_encoder_sin_cos_value_thread.join();
    }

    m_device->remove_all_receive_pdo_mapping();
}

bool AMCNode::start_device(const std::string &eds_path, std::string &description)
{

    bool ret = m_device->load_dictionary_from_eds(eds_path);
    if (!ret)
    {
        ROS_FATAL_STREAM("[AMCNode]: Node: " << (unsigned)m_id << " Failed to Load dictionary!");
        throw std::runtime_error("");
    }

    m_device->set_entry("sdo_size_indication", uint16_t(0x01), kaco::WriteAccessMethod::sdo);

    if (!setupHeartbeatConsumer(500))
    {
        description += "/Failed to setup hearbeat consumer for node ";
        description += std::to_string(m_id);
        description += "/";
        return false;
    }

    m_device->start();
    return true;
}

void AMCNode::setup_pdos()
{

    assert(m_alive);

    auto binding = std::bind(&AMCNode::process_state, this, std::placeholders::_1);

    map_tpdo(m_device, "Status word", std::move(binding), 0x180 + m_id, 0);

    map_rpdo(m_device, {{"controlword", 0}, {"Mode_Of_Operation", 2}}, 0x300 + m_id);

    m_device->set_entry("controlword", uint16_t(0x0), kaco::WriteAccessMethod::pdo);

    m_device->set_entry("Mode_Of_Operation", kaco::Value(int8_t(Mode::OperationMode::Interpolated_Position)), kaco::WriteAccessMethod::pdo);

    m_device->set_entry("pvt_generator_section/minimum_point_in_buffer", kaco::Value(uint16_t(10)));
    m_device->set_entry("pvt_generator_section/input_mode", kaco::Value(uint16_t(1)));
    m_device->set_entry("interpolation_data_configuration/interpolation_data_configuration_buffer_clear", kaco::Value(uint8_t(0)));

    m_device->add_custom_pdo_mapping(0x530 + m_id);
    const kaco::Value &v = m_device->get_entry("Mode_Of_Operation");
    assert(int8_t(v) == Mode::OperationMode::Interpolated_Position);

    m_device->add_receive_pdo_mapping(0x380 + m_id, "interpolation_data_configuration/interpolation_data_configuration_buffer_position", 0);

    m_device->add_receive_pdo_mapping(0x2B0 + m_id, "position_actual_value", 0);
    m_device->add_receive_pdo_mapping(0x2D0 + m_id, "torque_actual_value", 0);

    //auto drive_protection_status_binding = std::bind(&AMCNode::drive_protection_status, this, std::placeholders::_1);
    //auto system_protection_status_binding = std::bind(&AMCNode::system_protection_status, this, std::placeholders::_1);
    auto system_status_2_binding = std::bind(&AMCNode::system_status_2, this, std::placeholders::_1);
    //auto system_status_3_binding = std::bind(&AMCNode::system_status_3, this, std::placeholders::_1);

    //map_tpdo(m_device, "event_status_command/drive_protection_status", std::move(drive_protection_status_binding), 0x490+m_id, 0);
    //map_tpdo(m_device, "event_status_command/system_protection_status", std::move(system_protection_status_binding), 0x490+m_id, 2);
    map_tpdo(m_device, "event_status_command/drive/system_status_2", std::move(system_status_2_binding), 0x490+m_id, 4);
    //map_tpdo(m_device, "event_status_command/drive/system_status_3", std::move(system_status_3_binding), 0x490+m_id, 6);

    {
        const kaco::Value &v = m_device->get_entry("motor_parameters_section/encoder_sincos_error_window");
        double encoder_sincos_error_window = static_cast<double>(int16_t(v)) / pow(2, 14);
        ROS_INFO_STREAM("[AMCNode]: Before Setting: SinCos Error Window for Node " << (unsigned)m_id << " is: " << encoder_sincos_error_window);
    }

    if ((m_id == 4) || 
        (m_id == 8) || 
        (m_id == 12))
    {
        double temp_fake_window = 0.999;
        int16_t encoder_health_window = static_cast<int16_t>(temp_fake_window * pow(2, 14));
        m_device->set_entry("motor_parameters_section/encoder_sincos_error_window", kaco::Value(encoder_health_window));
    }
    else
    {
        int16_t encoder_health_window = static_cast<int16_t>(m_encoder_health_window * pow(2, 14));
        m_device->set_entry("motor_parameters_section/encoder_sincos_error_window", kaco::Value(encoder_health_window));
    }

    {
        const kaco::Value &v = m_device->get_entry("motor_parameters_section/encoder_sincos_error_window");
        double encoder_sincos_error_window = static_cast<double>(int16_t(v)) / pow(2, 14);
        ROS_INFO_STREAM("[AMCNode]: After Setting: SinCos Error Window for Node " << (unsigned)m_id << " is: " << encoder_sincos_error_window);
    }

    if ((m_id != 4) && \
        (m_id != 8) && \
        (m_id != 12))
    {

        EnDat21_EncoderValue encoder = EnDat21_EncoderValue(m_homing_value, m_gear, m_polarity);
        double min_count_value = -35.5*M_PI/180;
        encoder.absoluteRadToCount(min_count_value);
        double max_count_value = 88*M_PI/180;
        encoder.absoluteRadToCount(max_count_value);

        if (min_count_value > max_count_value) {
            double temp = min_count_value;
            min_count_value = max_count_value;
            max_count_value = temp;
        }

        double set_lower_measured = min_count_value;
        double set_lower_target = min_count_value + 1;

        double set_upper_measured = max_count_value;
        double set_upper_target = max_count_value - 1;

        double lower_measured_position_limit;
        double upper_measured_position_limit;
        double lower_target_position_limit;
        double upper_target_position_limit;

        {
            const kaco::Value &v = m_device->get_entry("position_actual_value");
            ROS_INFO_STREAM("[AMCNode]: Current Position for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)int32_t(v));
        }

        {
            const kaco::Value &v = m_device->get_entry("position_section/lower_measured_position_limit");
            lower_measured_position_limit = static_cast<double>(int32_t(v));
            ROS_INFO_STREAM("[AMCNode]: Before Setting: Lower Measured Position Limit for Node " << (unsigned)m_id << " is: " << std::fixed << lower_measured_position_limit);
        }

        {
            const kaco::Value &v = m_device->get_entry("position_section/upper_measured_position_limit");
            upper_measured_position_limit = static_cast<double>(int32_t(v));
            ROS_INFO_STREAM("[AMCNode]: Before Setting: Upper Measured Position Limit for Node " << (unsigned)m_id << " is: " << std::fixed << upper_measured_position_limit);
        }

        {
            const kaco::Value &v = m_device->get_entry("position_section/lower_target_position_limit");
            lower_target_position_limit = static_cast<double>(int32_t(v));
            ROS_INFO_STREAM("[AMCNode]: Before Setting: Lower Target Position Limit for Node " << (unsigned)m_id << " is: " << std::fixed << lower_target_position_limit);
        }

        {
            const kaco::Value &v = m_device->get_entry("position_section/upper_target_position_limit");
            upper_target_position_limit = static_cast<double>(int32_t(v));
            ROS_INFO_STREAM("[AMCNode]: Before Setting: Upper Target Position Limit for Node " << (unsigned)m_id << " is: " << std::fixed << upper_target_position_limit);
        }

        if (set_lower_measured > upper_measured_position_limit)
        {
            m_device->set_entry("position_section/upper_measured_position_limit", kaco::Value(static_cast<int32_t>(set_upper_measured)));
            m_device->set_entry("position_section/lower_measured_position_limit", kaco::Value(static_cast<int32_t>(set_lower_measured)));
        }
        else
        {
            m_device->set_entry("position_section/lower_measured_position_limit", kaco::Value(static_cast<int32_t>(set_lower_measured)));
            m_device->set_entry("position_section/upper_measured_position_limit", kaco::Value(static_cast<int32_t>(set_upper_measured))); 
        }

        if (set_lower_target > upper_target_position_limit)
        {
            m_device->set_entry("position_section/upper_target_position_limit", kaco::Value(static_cast<int32_t>(set_upper_target)));
            m_device->set_entry("position_section/lower_target_position_limit", kaco::Value(static_cast<int32_t>(set_lower_target)));
        }
        else
        {
            m_device->set_entry("position_section/lower_target_position_limit", kaco::Value(static_cast<int32_t>(set_lower_target)));
            m_device->set_entry("position_section/upper_target_position_limit", kaco::Value(static_cast<int32_t>(set_upper_target))); 
        }

        {
            const kaco::Value &v = m_device->get_entry("position_section/lower_measured_position_limit");
            ROS_INFO_STREAM("[AMCNode]: After Setting: Lower Measured Position Limit for Node " << (unsigned)m_id << " is: " << std::fixed <<static_cast<double>(int32_t(v)));
        }

        {
            const kaco::Value &v = m_device->get_entry("position_section/upper_measured_position_limit");
            ROS_INFO_STREAM("[AMCNode]: After Setting: Upper Measured Position Limit for Node " << (unsigned)m_id << " is: " << std::fixed <<static_cast<double>(int32_t(v)));
        }

        {
            const kaco::Value &v = m_device->get_entry("position_section/lower_target_position_limit");
            ROS_INFO_STREAM("[AMCNode]: After Setting: Lower Target Position Limit for Node " << (unsigned)m_id << " is: " << std::fixed <<static_cast<double>(int32_t(v)));
        }

        {
            const kaco::Value &v = m_device->get_entry("position_section/upper_target_position_limit");
            ROS_INFO_STREAM("[AMCNode]: After Setting: Upper Target Position Limit for Node " << (unsigned)m_id << " is: " << std::fixed << static_cast<double>(int32_t(v)));
        }


        {
            const kaco::Value &v = m_device->get_entry("position_section/position_limits_control");
            ROS_INFO_STREAM("[AMCNode]: Before Setting: Position Limites Control for Node " << (unsigned)m_id << " is: " << (unsigned)int16_t(v));
        }

        m_device->set_entry("position_section/position_limits_control", kaco::Value(static_cast<int16_t>(3)));

        {
            const kaco::Value &v = m_device->get_entry("position_section/position_limits_control");
            ROS_INFO_STREAM("[AMCNode]: After Setting: Position Limites Control for Node " << (unsigned)m_id << " is: " << (unsigned)int16_t(v));
        }


    }

    {

        {
            const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_position_following_error_limit_exceeded");
            ROS_INFO_STREAM("[AMCNode]: Before setting 'Event Action for Position Following Error Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }

        if (m_disable_position_following_error)
            m_device->set_entry("event_handling_section/event_action_position_following_error_limit_exceeded", kaco::Value(static_cast<uint16_t>(0)));
        else
            m_device->set_entry("event_handling_section/event_action_position_following_error_limit_exceeded", kaco::Value(static_cast<uint16_t>(1)));

        {
            const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_position_following_error_limit_exceeded");
            ROS_INFO_STREAM("[AMCNode]: After setting 'Event Action for Position Following Error Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }

        {
            const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_lower_measured_position_limit_exceeded");
            ROS_INFO_STREAM("[AMCNode]: Before setting 'Event Action for Lower Measured Position Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }

        m_device->set_entry("event_handling_section/event_action_lower_measured_position_limit_exceeded", kaco::Value(static_cast<uint16_t>(1)));

        {
            const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_lower_measured_position_limit_exceeded");
            ROS_INFO_STREAM("[AMCNode]: After setting 'Event Action for Lower Measured Position Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }

        {
            const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_upper_measured_position_limit_exceeded");
            ROS_INFO_STREAM("[AMCNode]: Before setting 'Event Action for Upper Measured Position Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }

        m_device->set_entry("event_handling_section/event_action_upper_measured_position_limit_exceeded", kaco::Value(static_cast<uint16_t>(1)));

        {
            const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_upper_measured_position_limit_exceeded");
            ROS_INFO_STREAM("[AMCNode]: After setting 'Event Action for Upper Measured Position Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }

        {
          const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_lower_target_position_limit_exceeded");
          ROS_INFO_STREAM("[AMCNode]: Before setting 'Event Action for Lower Target Position Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }

        m_device->set_entry("event_handling_section/event_action_lower_target_position_limit_exceeded", kaco::Value(static_cast<uint16_t>(1)));

        {
          const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_lower_target_position_limit_exceeded");
          ROS_INFO_STREAM("[AMCNode]: After setting 'Event Action for Lower Target Position Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }
        
        {
          const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_upper_target_position_limit_exceeded");
          ROS_INFO_STREAM("[AMCNode]: Before setting 'Event Action for Upper Target Position Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }

        m_device->set_entry("event_handling_section/event_action_upper_target_position_limit_exceeded", kaco::Value(static_cast<uint16_t>(1)));

        {
          const kaco::Value &v = m_device->get_entry("event_handling_section/event_action_upper_target_position_limit_exceeded");
          ROS_INFO_STREAM("[AMCNode]: After setting 'Event Action for Upper Target Position Limit' for Node " << (unsigned)m_id << " is: " << std::fixed << (unsigned)uint16_t(v));
        }
    }

}

double AMCNode::readEncoderHealth() const
{
    const kaco::Value &encoder_health = m_device->get_entry("miscellaneous_driver_values/encoder_health");
    double health = encoder_health_conversion(int16_t(encoder_health));
    return health;
}

void AMCNode::encoderHealthThread(double f)
{

    while (ros::ok())
    {
        std_msgs::Float64 msg;
        msg.data = readEncoderHealth();
        m_encoder_health_publisher.publish(msg);

        std::unique_lock<std::mutex> lk(m_thread_mutex);
        auto now = std::chrono::system_clock::now();

        if (m_thread_cond.wait_until(lk, now + std::chrono::milliseconds(static_cast<int>(1000 / f)),
                                     [this]()
                                     { return this->m_encoder_health_value_thread_boolean == false; }))
        {
            return;
        }
    }
}

double AMCNode::readSinValue() const
{
    const kaco::Value &encoder_sin_input = m_device->get_entry("miscellaneous_driver_values/encoder_sine_input");
    return encoder_sin_input_conversion(int16_t(encoder_sin_input));
}

double AMCNode::readCosValue() const
{
    const kaco::Value &encoder_cos_input = m_device->get_entry("miscellaneous_driver_values/encoder_cosine_input");
    return encoder_cos_input_conversion(int16_t(encoder_cos_input));
}

void AMCNode::encoderSinCosThread(double f)
{

    while (ros::ok())
    {
        std_msgs::Float64 msg;

        msg.data = readSinValue();
        m_encoder_sin_value_publisher.publish(msg);

        msg.data = readCosValue();
        m_encoder_cos_value_publisher.publish(msg);

        std::unique_lock<std::mutex> lk(m_sin_cos_thread_mutex);
        auto now = std::chrono::system_clock::now();

        if (m_sin_cos_thread_cond.wait_until(lk, now + std::chrono::milliseconds(static_cast<int>(1000 / f)),
                                             [this]()
                                             { return this->m_encoder_sin_cos_value_thread_boolean == false; }))
        {
            return;
        }
    }
}

bool AMCNode::errorCodeCB(nexus_action_service_definition::amcErrorCode::Request &rqt, nexus_action_service_definition::amcErrorCode::Response &resp)
{
    std::string error_description;
    operationEnableFailHandle(error_description);
    resp.val = error_description;
    return true;
}

void AMCNode::operationEnableFailHandle(std::string &error_description)
{
    readErrorsViaSDO(error_description);
}

void AMCNode::readErrorsViaSDO(std::string &error_description) const
{

    bool running_error = false;

    try
    {
        const kaco::Value &drive_protection_status = m_device->get_entry("event_status_command/drive_protection_status");
        error_description += interpret_drive_protection_status(uint16_t(drive_protection_status), m_id, running_error);
    }
    catch (...)
    {
        ROS_ERROR_STREAM((unsigned)(this->get_id()) << ": Failed to read event_status_command/drive_protection_status SDO from device upon crash");
        return;
    }

    try
    {
        const kaco::Value &system_protection_status = m_device->get_entry("event_status_command/system_protection_status");
        error_description += interpret_system_protection_status(uint16_t(system_protection_status), m_id, running_error);
    }
    catch (...)
    {
        ROS_ERROR_STREAM((unsigned)(this->get_id()) << ": Failed to read event_status_command/system_protection_status SDO from device upon crash");
        return;
    }

    try
    {
        const kaco::Value &system_status_2 = m_device->get_entry("event_status_command/drive/system_status_2");
        error_description += interpret_system_status_2(uint16_t(system_status_2), m_id, running_error);
    }
    catch (...)
    {
        ROS_ERROR_STREAM((unsigned)(this->get_id()) << ": Failed to read event_status_command/drive/system_status_2 SDO from device upon crash");
        return;
    }

    try
    {
        const kaco::Value &encoder_fault_word = m_device->get_entry("miscellaneous_driver_values/encoder_fault_word_1");
        error_description += interpret_encoder_fault_word_endat(int16_t(encoder_fault_word), m_id, running_error);
    }
    catch (...)
    {
        ROS_ERROR_STREAM((unsigned)(this->get_id()) << ": Failed to read miscellaneous_driver_values/encoder_fault_word_1 SDO from device upon crash");
        return;
    }
}

void AMCNode::drive_protection_status(const kaco::Value &value) const
{
    bool err;
    std::string status = interpret_drive_protection_status(uint16_t(value), m_id, err) ;
    if (err)
    {
        ROS_ERROR(status.c_str());
    } 
    else
    {
        ROS_WARN(status.c_str());
    }
}

void AMCNode::system_protection_status(const kaco::Value &value) const
{
    bool err;
    std::string status = interpret_system_protection_status(uint16_t(value), m_id, err) ;
    if (err)
    {
        ROS_ERROR(status.c_str());
    } 
    else
    {
        ROS_WARN(status.c_str());
    }
}

void AMCNode::system_status_2(const kaco::Value &value) const
{
    bool err;
    std::string status = interpret_system_status_2(uint16_t(value), m_id, err);
    if (err)
    {
        ROS_ERROR(status.c_str());
    } 
    else
    {
        ROS_WARN(status.c_str());
    }
}

void AMCNode::system_status_3(const kaco::Value &value) const
{
    bool err;
    std::string status = interpret_system_status_3(uint16_t(value), m_id, err) ;
    if (err)
    {
        ROS_ERROR(status.c_str());
    } 
    else
    {
        ROS_WARN(status.c_str());
    }
}

void AMCNode::bringUpProfile()
{
    m_motion_profile = std::make_shared<InterpolatedPosition>(m_nh, m_pnh, m_device, m_loop_rate);
    m_motion_profile->bringUp();
    m_motion_profile->enable(true);
}
