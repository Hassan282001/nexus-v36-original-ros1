#include "motor_nodes/motor_node.h"

HeartBeatConsumer::HeartBeatConsumer(kaco::Device &device, kaco::Core &core, uint8_t node_id, DS402Node &node) : m_device(device), m_core(core), m_id(node_id), m_node(node)
{
    timepoll_bool = false;
}

HeartBeatConsumer::~HeartBeatConsumer()
{
    m_core.nmt.unregister_device_alive_callback(m_id);
    timepoll_bool = true;
    if (time_poll_thread_.joinable())
        time_poll_thread_.join();
}

bool HeartBeatConsumer::setupHeartBeatProtocol(uint16_t time)
{

    m_core.nmt.unregister_device_alive_callback(m_id);
    producer_heartbeat_time_ = time;

    const kaco::Value &v = m_device.get_entry(uint16_t(0x1017), uint8_t(0x00));

    if (!(uint16_t(v) == producer_heartbeat_time_))
    {
        m_device.set_entry(uint16_t(0x1017), uint8_t(0x00), kaco::Value(producer_heartbeat_time_));
    }

    m_device_alive_callback_functional = std::bind(&HeartBeatConsumer::pulse, this);

    m_core.nmt.register_device_alive_callback(m_id, m_device_alive_callback_functional);

    if (!time_poll_thread_.joinable())
    {
        std::promise<bool> success;
        std::future<bool> f = success.get_future();

        time_poll_thread_ = std::thread(&HeartBeatConsumer::time_poll_thread, this, std::move(success));

        f.wait();
        bool ret = f.get();
        return ret;
    }

    return true;
}

void HeartBeatConsumer::pulse()
{
    boost::mutex::scoped_lock lock(time_elapsed_mutex_);
    begin = std::chrono::steady_clock::now();
    cond_.notify_all();
}

void HeartBeatConsumer::time_poll_thread(std::promise<bool> &&p)
{
    if (!waitForFirst())
    {
        ROS_FATAL_STREAM("[HeartBeat]: Error! failed to get first heartbeat " << (unsigned)m_id);
        p.set_value(false);
        return;
    }

    p.set_value(true);

    std::chrono::steady_clock::time_point end;
    int milliseconds;

    uint16_t mult_producer_heartbeat_time = producer_heartbeat_time_ * 12;

    ros::Rate r(1 / (static_cast<double>(producer_heartbeat_time_) * 0.001));

    while (ros::ok())
    {

        if (timepoll_bool)
            return;

        end = std::chrono::steady_clock::now();
        milliseconds = getDifference(end);
        if (milliseconds > mult_producer_heartbeat_time){
            std::string technical_error_message;
           
            technical_error_message = "[";
            technical_error_message += m_node.m_node_type;
            technical_error_message += "]: ";

            technical_error_message += "Heartbeat Timeout ";
            technical_error_message += std::to_string(m_device.get_node_id());
            
            ROS_FATAL(technical_error_message.c_str());

            std::string summary_error_message;
            summary_error_message = "The heartbeats for the device with id " + std::to_string(m_device.get_node_id()) + ", which is a " + m_node.m_node_type + " are no longer streaming on the CAN bus\n";
            summary_error_message += "This either means that one node is dead, or, more likely, problem has caused all traffic to cease on the CAN line\n";
            
            std::string recommended_action_message;
            recommended_action_message = "**Notify Engineering Supervisor**\n\n";
            recommended_action_message += "If the device mentioned above is a LINAK or SEVCON, it is most likely the entire CAN bus is dead.\n";
            recommended_action_message += "1. Bring down the stack with the stop script\n";
            recommended_action_message += "2. Run the following terminal commands:\n";
            recommended_action_message += "\t/bin/ip link set canslow down\n";
            recommended_action_message += "\t/bin/ip link set canslow up type can bitrate 500000\n";
            recommended_action_message += "3. Restart the stack, but before initialzing, bring up a new screen and run \"candump canslow\"\n";
            recommended_action_message += "4. Proceed with the initialization, observing the candump terminal.\n";
            recommended_action_message += "\tIf no traffic appears on the CAN dump, the initialization will fail. Escalate to senior engineering.\n";
            recommended_action_message += "\tIf traffic appears on the CAN dump, but initialization fails because the previously mentioned node fails, escalate to senior engineering.\n";
            recommended_action_message += "5. If success, remember to log problem and downtime\n";
            
            m_node.setErrorMessage(technical_error_message,
                                   summary_error_message,
                                   recommended_action_message
                                   
                                   );
            m_node.setSoftwareError(true);
            return;
        }

        r.sleep();
    }
}

int HeartBeatConsumer::waitForFirst()
{

    boost::mutex::scoped_lock lock(time_elapsed_mutex_);
    const boost::chrono::milliseconds state_switch_timeout_(5000);
    time_point abstime = get_abs_time(state_switch_timeout_);

    if (cond_.wait_until(lock, abstime) == boost::cv_status::no_timeout)
    {
        return 1;
    }
    else
    {

        return 0;
    }
}

int HeartBeatConsumer::getDifference(const std::chrono::steady_clock::time_point &end)
{
    boost::mutex::scoped_lock lock(time_elapsed_mutex_);
    return std::chrono::duration_cast<std::chrono::milliseconds>(end - begin).count();
}