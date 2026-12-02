#include "motor_nodes/motor_node.h"
#include "utility/check_bit.h"
#include "canopen/emcy_interpret.h"
#include <ros/console.h>
#include <std_msgs/Float32.h>


LINAKNode::LINAKNode(kaco::Core& core, uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, bool polarity, const double& max_stroke, bool height_actuator, std::string node_type) 
	: MotorNode(core, node_id, nh, pnh, loop_rate, node_type), m_polarity(polarity), m_max_stroke(max_stroke), m_height_actuator(height_actuator)
{ 

    uint16_t emcy_cob_id = 0x80 + m_id;
    auto emcy_binding = std::bind(&LINAKNode::emcy_received_callback, this, std::placeholders::_1);
    m_core.emcy.add_received_callback(emcy_cob_id, std::move(emcy_binding));

    std::string current_string = "linak_" + std::to_string(m_id) + "/current";
    m_current_publisher = m_nh.advertise<std_msgs::Float32>(current_string, 1, true);


}

LINAKNode::~LINAKNode()
{
    uint16_t emcy_cob_id = 0x80 + m_id;
    m_core.emcy.remove_received_callback(emcy_cob_id);
    m_device->remove_receive_pdo_mapping(0x180 + m_id);
}

void LINAKNode::initialize()
{
}

void LINAKNode::start_device(const std::string &eds_path, LINAKDriver &driver)
{

    m_device->load_dictionary_from_eds(eds_path);

    m_device->start();

    uint16_t id_message = 69;
    const uint16_t heartbeat_time = 200;
    uint32_t heartbeatproducermessage = (id_message << 16) + heartbeat_time;
    m_device->set_entry(uint16_t(0x1016), uint8_t(0x01), kaco::Value(heartbeatproducermessage), kaco::WriteAccessMethod::sdo);
}

void LINAKNode::emcy_received_callback(const std::vector<uint8_t> &value)
{
    std::string technical_error_message = "[";
    technical_error_message += m_node_type;
    technical_error_message += "]: ";
    interpret_emcy(value, m_id, technical_error_message);
    m_device->set_entry("actuator_command/position", kaco::Value(uint16_t(64256)), kaco::WriteAccessMethod::pdo);
    ROS_ERROR(technical_error_message.c_str());

    std::string summary_error_message = "N/A";

    std::string recommended_action_message;
    recommended_action_message += "**Operator**\n";
    recommended_action_message += "If the technical error message above mentions voltage or current, it is possible the voltage supplied to the " + m_node_type + " is compromised.\n";
    recommended_action_message += "1. Check the battery voltage; This can be done using Grafana, or running \"rostopic echo /nexus/battery_voltage\", or checking the DSE controller by the generator\n";
    recommended_action_message += "\tIf the battery voltage is low (below 49), check if the generator is On. If the Generator system is fine, escalate to Hardware Engineering\n";
    recommended_action_message += "\tIf the batter voltage is fine, we want to restart the stack\n";
    recommended_action_message += "2. After restarting\n";
    recommended_action_message += "\tif the LINAK's fail to initialize, escalate to Engineering\n";
    recommended_action_message += "\tif the LINAK's succesfully initialize, but the same problem happens shortly after operation starts, escalate to Engineering\n";
    recommended_action_message += "\tif the LINAK Node(s) in question are 9-12, those are height linaks. One option is to put the robot in manual, and initialize without height, assuming the picker frame height is where you want it\n";
    
    if (!m_height_actuator)
    {

        setErrorMessage(technical_error_message,
                                summary_error_message,
                                recommended_action_message
                                );
        setSoftwareError(true);
    }    
    
}

void LINAKNode::setup_pdos()
{

    auto binding = std::bind(&LINAKNode::error_code_callback, this, std::placeholders::_1);
    map_tpdo(m_device, "actuator_status/error_code", std::move(binding), 0x180 + m_id, 4);

    auto binding2 = std::bind(&LINAKNode::status_flags_callback, this, std::placeholders::_1);
    map_tpdo(m_device, "actuator_status/status_flags", std::move(binding2), 0x180 + m_id, 3);

    auto binding3 = std::bind(&LINAKNode::current_callback, this, std::placeholders::_1);
    map_tpdo(m_device, "actuator_status/current", std::move(binding3), 0x180 + m_id, 2);

    auto binding4 = std::bind(&LINAKNode::position_callback, this, std::placeholders::_1);
    map_tpdo(m_device, "actuator_status/position", std::move(binding4), 0x180 + m_id, 0);

    std::string entry_name = "actuator_command/position";
    m_device->set_entry_write_access_method(entry_name, kaco::WriteAccessMethod::pdo);

    entry_name = "actuator_command/current";
    m_device->set_entry_write_access_method(entry_name, kaco::WriteAccessMethod::pdo);
    m_device->set_entry(entry_name, kaco::Value(uint8_t(0xFB)));

    entry_name = "actuator_command/speed";
    m_device->set_entry_write_access_method(entry_name, kaco::WriteAccessMethod::pdo);
    m_device->set_entry(entry_name, kaco::Value(uint8_t(0xFB)));

    entry_name = "actuator_command/soft_start";
    m_device->set_entry_write_access_method(entry_name, kaco::WriteAccessMethod::pdo);
    m_device->set_entry(entry_name, kaco::Value(uint8_t(0xFB)));

    entry_name = "actuator_command/soft_stop";
    m_device->set_entry_write_access_method(entry_name, kaco::WriteAccessMethod::pdo);
    m_device->set_entry(entry_name, kaco::Value(uint8_t(0xFB)));

    m_device->add_transmit_pdo_mapping(0x200 + m_id, {{"actuator_command/position", 0}, {"actuator_command/current", 2}, {"actuator_command/speed", 3}, {"actuator_command/soft_start", 4}, {"actuator_command/soft_stop", 5}}, kaco::TransmissionType::ON_CHANGE, std::chrono::milliseconds(0), true);

    // clear errorCode Register
    m_device->set_entry("actuator_command/position", kaco::Value(uint16_t(64256)), kaco::WriteAccessMethod::pdo);

    //m_device->add_receive_pdo_mapping(0x180 + m_id, "actuator_status/position", 0);

    double current_limit;
    current_limit = static_cast<double>(uint8_t(m_device->get_entry("diagnostic/current_limit_out")))*0.25;
    ROS_INFO_STREAM("[LINAKNode]: Before Setting: diagnostic/current_limit_out Node " << (unsigned)m_id << " is: " << current_limit);

    current_limit = 10/0.25;
    m_device->set_entry("diagnostic/current_limit_out", kaco::Value(uint8_t(current_limit)), kaco::WriteAccessMethod::sdo);

    current_limit = static_cast<double>(uint8_t(m_device->get_entry("diagnostic/current_limit_out")))*0.25;
    ROS_INFO_STREAM("[LINAKNode]: After Setting: diagnostic/current_limit_out Node " << (unsigned)m_id << " is: " << current_limit);

    current_limit = static_cast<double>(uint8_t(m_device->get_entry("diagnostic/current_limit_in")))*0.25;
    ROS_INFO_STREAM("[LINAKNode]: Before Setting: diagnostic/current_limit_in Node " << (unsigned)m_id << " is: " << current_limit);

    current_limit = 10/0.25;
    m_device->set_entry("diagnostic/current_limit_in", kaco::Value(uint8_t(current_limit)), kaco::WriteAccessMethod::sdo);

    current_limit = static_cast<double>(uint8_t(m_device->get_entry("diagnostic/current_limit_in")))*0.25;
    ROS_INFO_STREAM("[LINAKNode]: After Setting: diagnostic/current_limit_in Node " << (unsigned)m_id << " is: " << current_limit);

}

void LINAKNode::position_callback(const kaco::Value& value)
{
    uint16_t position = uint16_t(value);    
    if (position == 65024)
    {
        ROS_FATAL("Position Lost! %u", m_id);   
        std::string technical_error_message = "[LINAKNode]: Position Lost! " + std::to_string(m_id);
        ROS_ERROR(technical_error_message.c_str());
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to HW Engineering"));
        setSoftwareError(true);
    }
}   

void LINAKNode::current_callback(const kaco::Value &value)
{
    m_linak_state.read_current_state(uint8_t(value), m_id);

    std_msgs::Float32 msg;
    msg.data = static_cast<double>(m_linak_state.m_current_state.m_measured_current) * 0.25;
    m_current_publisher.publish(msg);

}

void LINAKNode::status_flags_callback(const kaco::Value &value)
{
    m_linak_state.read_status_flag(uint8_t(value), m_id);
    const std::vector<LINAKState::StatusFlags> &local_status_flags = m_linak_state.get_status_flag();

    for (const auto &local_status_flag : local_status_flags)
    {
        switch (local_status_flag)
        {
            if (local_status_flag == LINAKState::SF_EOS_in || local_status_flag == LINAKState::SF_EOS_out)
            {
                if (m_motion_profile != nullptr)
                {
                    m_motion_profile->enable(true);
                    std::dynamic_pointer_cast<ProfilePositionLinak>(m_motion_profile)->setIsHoming(false);
                }
            }
            else if (local_status_flag == LINAKState::SF_Over_current)
            {
                if (m_motion_profile != nullptr)
                    m_motion_profile->enable(false);

                std::string technical_error_message = "[LINAKNode]: SF_Over_current " + std::to_string(m_id);
                ROS_ERROR(technical_error_message.c_str());
                setErrorMessage(technical_error_message, 
                                std::string("N/A"),
                                std::string("1. Escalate to HW Engineering"));
                setSoftwareError(true);
            }
            else if (local_status_flag == LINAKState::SF_Running_out || local_status_flag == LINAKState::SF_Running_in)
            {
                std::dynamic_pointer_cast<ProfilePositionLinak>(m_motion_profile)->setIsHoming(true);
            }
            else if (local_status_flag == LINAKState::SF_CanOpen_heartBeat_needed)
            {
                ROS_ERROR_STREAM("[LINAKNode]: SF_CanOpen_heartBeat_needed " << m_id);
                if (m_motion_profile != nullptr)
                    m_motion_profile->enable(false);
            }
            else
            {
                // Default case, do nothing
            }  
        }
    }
}

void LINAKNode::error_code_callback(const kaco::Value &value)
{
    m_linak_state.read_error_code(uint8_t(value));
    LINAKState::ErrorCode local_error_code = m_linak_state.get_error_code();

    if (local_error_code == LINAKState::EC_No_error) {
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(true);
    }
    else if (local_error_code == LINAKState::EC_Need_stop_command) {
        m_device->set_entry("actuator_command/position", kaco::Value(uint16_t(64259)), kaco::WriteAccessMethod::pdo);
    }
    else if (local_error_code == LINAKState::EC_Hall_error) {
        ROS_ERROR_STREAM("EC_Hall_error " << m_id);
        std::string technical_error_message = "EC_Hall_error " + std::to_string(m_id);
        ROS_ERROR(technical_error_message.c_str());
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to HW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_Over_voltage) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_Over_voltage " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_Over_voltage " + std::to_string(m_id);
        ROS_ERROR(technical_error_message.c_str());
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to HW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_Under_voltage) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_Under_voltage " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_Under_voltage " + std::to_string(m_id);
        ROS_ERROR(technical_error_message.c_str());
        std::string recommended_action_message;
        recommended_action_message = "**Operator**\n";
        recommended_action_message += "It is possible the voltage supplied to the " + m_node_type + " is compromised.\n";
        recommended_action_message += "1. Check the battery voltage; This can be done using Grafana, or running \"rostopic echo /nexus/battery_voltage\", or checking the DSE controller by the generator\n";
        recommended_action_message += "\tIf the battery voltage is low (below 49), check if the generator is On. If the Generator system is fine, escalate to Hardware Engineering\n";
        recommended_action_message += "\tIf the batter voltage is fine, we want to restart the stack\n";
        recommended_action_message += "2. After restarting\n";
        recommended_action_message += "\tif the LINAK's fail to initialize, escalate to Engineering\n";
        recommended_action_message += "\tif the LINAK's succesfully initialize, but the same problem happens shortly after operation starts, escalate to Engineering\n";
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        recommended_action_message);
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_Under_Failed_to_maintain_heartbeat) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_Under_Failed_to_maintain_heartbeat " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_Under_Failed_to_maintain_heartbeat " + std::to_string(m_id);
        ROS_ERROR(technical_error_message.c_str());
        setErrorMessage(technical_error_message, 
                        std::string("This error indicates that the bcs computer has failed to keep sending heartbeats to the linak node. This may be a software slowdown, or a bandwidth issue on the CAN line."),
                        std::string("1. Escalate to SW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_EOS_error) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_EOS_error " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_EOS_error " + std::to_string(m_id);
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to SW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_Temperature_error) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_Temperature_error " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_Temperature_error " + std::to_string(m_id);
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to HW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_Heartbeat_error) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_Heartbeat_error " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_Heartbeat_error " + std::to_string(m_id);
        setErrorMessage(technical_error_message, 
                        std::string("This error indicates that the bcs computer has failed to keep sending heartbeats to the linak node. This may be a software slowdown, or a bandwidth issue on the CAN line."),
                        std::string("1. Escalate to SW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_SMPS_error) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_SMPS_error " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_SMPS_error " + std::to_string(m_id);
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to SW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_Current_measurement) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_Current_measurement " << m_id);
        std::string technical_error_message = "EC_Current_measurement " + std::to_string(m_id);
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to SW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_Internal_Fault) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_Internal_Fault " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_Internal_Fault " + std::to_string(m_id);
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to SW Engineering"));
        setSoftwareError(true);
    }
    else if (local_error_code == LINAKState::EC_External_Fault) {
        ROS_ERROR_STREAM("[LINAKNode]: EC_External_Fault " << m_id);
        if (m_motion_profile != nullptr)
            m_motion_profile->enable(false);
        std::string technical_error_message = "EC_External_Fault " + std::to_string(m_id);
        setErrorMessage(technical_error_message, 
                        std::string("N/A"),
                        std::string("1. Escalate to SW Engineering"));
        setSoftwareError(true);
    }
}

void LINAKNode::runIn() const
{
    if (m_motion_profile != nullptr)
    {
        std::dynamic_pointer_cast<ProfilePositionLinak>(m_motion_profile)->run_in();
    }
    else
    {
        ROS_ERROR_STREAM("[LINAKNode]: pp_linak is a nullptr!");
    }
}

void LINAKNode::runOut() const
{
    if (m_motion_profile != nullptr)
    {
        std::dynamic_pointer_cast<ProfilePositionLinak>(m_motion_profile)->run_out();
    }
    else
    {
        ROS_ERROR_STREAM("[LINAKNode]: pp_linak is a nullptr!");
    }
}

bool LINAKNode::isHomed() const
{
    assert(m_motion_profile != nullptr);
    return std::dynamic_pointer_cast<ProfilePositionLinak>(m_motion_profile)->isHomed();
}

void LINAKNode::bringUpProfile()
{
    m_motion_profile = std::make_shared<ProfilePositionLinak>(m_nh, m_pnh, m_device, m_loop_rate, m_polarity, m_max_stroke, m_height_actuator);
    m_motion_profile->bringUp();
    m_motion_profile->enable(true);
}

void LINAKNode::operationToggle(bool enable)
{
    if (m_motion_profile != nullptr)
        m_motion_profile->enable(enable);

    if (!enable)
    {
        m_device->set_entry("actuator_command/position", kaco::Value(uint16_t(64259)), kaco::WriteAccessMethod::pdo);
    }
}
