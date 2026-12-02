#include "motor_nodes/motor_node.h"
#include "sevcon/sevcon_interpret_emcy_code.h"

SEVCONNode::SEVCONNode(kaco::Core& core,  uint8_t node_id, ros::NodeHandle& nh, ros::NodeHandle& pnh, const double& loop_rate, const double& gear_ratio, bool polarity) 
	: DS402Node(core, node_id, nh, pnh, loop_rate, "SEVCON"), m_gear_ratio(gear_ratio), m_polarity(polarity)
{ 
    m_node_type = "SEVCON";
    
    uint16_t emcy_cob_id = 0x80 + m_id;
    auto emcy_binding = std::bind(&SEVCONNode::emcy_received_callback, this, std::placeholders::_1);
    m_core.emcy.add_received_callback(emcy_cob_id, std::move(emcy_binding));
}

SEVCONNode::~SEVCONNode()
{
    uint16_t emcy_cob_id = 0x80 + m_id;
    m_core.emcy.remove_received_callback(emcy_cob_id);
    m_device->remove_receive_pdo_mapping(0x280 + m_id);
    m_device->remove_receive_pdo_mapping(0x480 + m_id);
}

void SEVCONNode::login()
{
    kaco::Value val_before = m_device->get_entry_via_sdo(0x5000, 0x01, kaco::Type::uint8);
    if (uint8_t(val_before) == 4)
        return;

    uint16_t password = 19423;
    m_device->set_entry_via_sdo(0x5000, 0x02, kaco::Value(password));
    kaco::Value val_after = m_device->get_entry_via_sdo(0x5000, 0x01, kaco::Type::uint8);
    assert(uint8_t(val_after) == 4);
}

bool SEVCONNode::start_device(const std::string &eds_path, std::string &description)
{

    login();

    m_device->load_dictionary_from_eds(eds_path);
    if (!setupHeartbeatConsumer(500))
    {
        description += "/Failed to setup heartbeat consumer for node ";
        description += std::to_string(m_id);
        description += "/";
        return false;
    }

    m_device->start();
    return true;
}

void SEVCONNode::getVelocity(double &v) const
{
    if (m_motion_profile == nullptr)
    {
        ROS_FATAL("Trying to get Velocity before m_pv is initialized.");
        v = 0;
        return;
    }
    std::dynamic_pointer_cast<ProfileVelocity>(m_motion_profile)->getVelocity(v);
}

void SEVCONNode::disengageBrake()
{
    uint16_t break_contactor_v = 24 * 256;
    m_device->set_entry_via_sdo(0x6C11, 0x02, kaco::Value(break_contactor_v));
}

void SEVCONNode::setup_pdos()
{
    assert(m_alive);
    assert(!m_software_error_state);

    auto binding = std::bind(&SEVCONNode::process_state, this, std::placeholders::_1);
    map_tpdo(m_device, "statusword", std::move(binding), 0x280 + m_id, 6);

    map_rpdo(m_device, {{"controlword", 0}, {"Target speed", 2}, {"Maximum torque", 6}}, 0x200 + m_id);

    m_device->set_entry("controlword", uint16_t(0x0), kaco::WriteAccessMethod::pdo);
    m_device->set_entry("Target speed", int32_t(0x0), kaco::WriteAccessMethod::pdo);
    uint16_t max_torque = 1000;
    m_device->set_entry("Maximum torque", max_torque, kaco::WriteAccessMethod::pdo);

    uint32_t max_acceleration = 500;
    m_device->set_entry("Maximum acceleration rate", max_acceleration, kaco::WriteAccessMethod::sdo);

    m_device->add_receive_pdo_mapping(0x480 + m_id, "Velocity", 4);

    return;
}

void SEVCONNode::emcy_received_callback(const std::vector<uint8_t> &value) const
{
    sevcon_interpret_emcy_code(value, m_id);
}

void SEVCONNode::operationEnableFailHandle(std::string &description)
{
    try
    {
        bool ret;
        std::string object_name = "node_fault_information/number_of_faults_currently_active.";
        double num_faults;
        ret = getObject(object_name, num_faults);
        ROS_ERROR("Number of Faults active on node %d: %f", unsigned(m_id), num_faults);
        description += "Number of Faults active on node ";
        description += std::to_string(m_id);
        description += ": ";
        description += std::to_string(num_faults);

        if (num_faults > 0)
        {
            for (int i = 0; i < static_cast<int>(num_faults); i++)
            {
                ROS_ERROR("Reading fault number %d, on node %d...", i, unsigned(m_id));

                object_name = "node_fault_information/select_position_in_fault_list_to_read_from_5300h,_3";
                double fault_number = static_cast<double>(i);
                setObject(object_name, fault_number);

                double fault_id;
                object_name = "node_fault_information/id_of_fault_at_position_selected_in_5300h,_2.";
                ret = getObject(object_name, fault_id);

                object_name = "event_information/event_id";
                setObject(object_name, fault_id);

                object_name = "event_information/event_name";
                std::string fault_description;
                ret = getObject(object_name, fault_description);
                ROS_ERROR("Fault Description Read from node %d: %s", unsigned(m_id), fault_description.c_str());
                description += '\n';
                description += "Fault Description Read from node ";
                description += std::to_string(m_id);
                description += ": ";
                description += fault_description;
                description += '\n';
            }
        }
    }
    catch (...)
    {
        ROS_ERROR("Exception reading Fault List for node %d", unsigned(m_id));
    }

    return;
}

void SEVCONNode::bringUpProfile()
{
    m_motion_profile = std::make_shared<ProfileVelocity>(m_nh, m_pnh, m_device, m_loop_rate, m_gear_ratio, m_polarity);
    m_motion_profile->bringUp();
    m_motion_profile->enable(true);
}
