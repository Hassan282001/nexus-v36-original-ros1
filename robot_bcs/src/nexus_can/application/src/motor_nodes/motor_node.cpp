#include "motor_nodes/motor_node.h"

MotorNode::MotorNode(kaco::Core& core, uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, std::string node_type)
: m_core(core), m_id(node_id), m_nh(nh), m_pnh(pnh), m_loop_rate(loop_rate), m_node_type(node_type)
{
    m_device = std::make_shared<kaco::Device>(m_core, m_id);
    m_software_error_state = false;
    m_return_from_sw_error_check = false;

}

/*
void MotorNode::testSoftwareErrorCB(const nexus_action_service_definition::TestSoftwareErrorGoalConstPtr &goal)
{
    setSoftwareError(true);
    nexus_action_service_definition::TestSoftwareErrorResult res;
    m_action_server.setSucceeded(res);
}
*/

void MotorNode::setErrorMessage(std::string technical_message, 
                                std::string summary_message,
                                std::string recommended_action)
{

    m_error_report.technical_error.data = technical_message;
    m_error_report.summary_error.data = summary_message;
    m_error_report.recommended_action.data = recommended_action;
}

void MotorNode::setSoftwareError(bool val)
{
    ROS_WARN_STREAM("[DS402Node]: Setting Node " << (unsigned)m_id << " software error to: " << val);
    std::unique_lock<std::mutex> lock(m_software_error_mutex);

    m_software_error_state = val;
    m_software_error_cv.notify_one();
}

void MotorNode::setSoftwareErrorReturn( bool v)
{
    std::unique_lock<std::mutex> lock(m_software_error_mutex);
    m_return_from_sw_error_check = v;
    m_software_error_cv.notify_one();
}

template<typename T>
void MotorNode::waitForErrorState(T& instance, void(T::*method)(const nexus_action_service_definition::errorReport&, uint8_t), uint8_t node_key) {
    std::unique_lock<std::mutex> lock(m_software_error_mutex);
    while (!m_software_error_cv.wait_for(lock, std::chrono::milliseconds(100), [this] {
        return m_software_error_state == true || m_return_from_sw_error_check;
    })) {}

    if (m_software_error_state) {
        (instance.*method)(m_error_report, node_key);
    }

}

bool MotorNode::setObject(const std::string &name, double &v)
{
    kaco::Type type = m_device->get_entry_type(name);
    switch (type)
    {
    case kaco::Type::uint8:
        m_device->set_entry(name, uint8_t(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::uint16:
        m_device->set_entry(name, uint16_t(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::uint32:
        m_device->set_entry(name, uint32_t(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::uint64:
        m_device->set_entry(name, uint64_t(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::int8:
        m_device->set_entry(name, int8_t(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::int16:
        m_device->set_entry(name, int16_t(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::int32:
        m_device->set_entry(name, int32_t(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::int64:
        m_device->set_entry(name, int64_t(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::real32:
        m_device->set_entry(name, float(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::real64:
        m_device->set_entry(name, double(v), kaco::WriteAccessMethod::sdo);
        break;

    case kaco::Type::string:
    case kaco::Type::boolean:
    case kaco::Type::octet_string:
    default:
        ROS_ERROR_STREAM("Not implemented type!");
    }

    return true;
}

bool MotorNode::getObject(const std::string &name, double &v) const
{
    const kaco::Value &val = m_device->get_entry(name);
    kaco::Type type = m_device->get_entry_type(name);
    return castValue(val, type, v);
}

bool MotorNode::getObject(const std::string &name, std::string &v) const
{
    const kaco::Value &val = m_device->get_entry(name);
    kaco::Type type = m_device->get_entry_type(name);

    if (type != kaco::Type::string)
    {
        ROS_ERROR("attempting to retreive value that is not a string!");
        return false;
    }
    v = val.string;
    return true;
}

std::shared_ptr<kaco::Device> MotorNode::getDevice() const
{
    return m_device;
}

void MotorNode::bringDownProfile()
{
    if (m_motion_profile != nullptr)
    {
        m_motion_profile->enable(false);
        m_motion_profile->bringDown();
        m_motion_profile.reset();
    }
    
}

template void MotorNode::waitForErrorState<MotorDriver>(MotorDriver&, void(MotorDriver::*)(const nexus_action_service_definition::errorReport&, uint8_t), uint8_t);
