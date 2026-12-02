#include <motor_drivers/sync_driver.h>

SYNCDriver::SYNCDriver(ros::NodeHandle &nh, double loop_rate, std::shared_ptr<kaco::Master> master)
    : m_nh(nh), m_loop_rate(loop_rate), m_master(master)
{
    m_stop_sync_atomic = false;
    m_sync_toggle_service = m_nh.advertiseService("sync_toggle", &SYNCDriver::syncToggleCB, this);
}

SYNCDriver::~SYNCDriver()
{
    stop_sync();
    m_master->stop();
}

bool SYNCDriver::syncToggleCB(nexus_action_service_definition::toggleSync::Request &rqt, nexus_action_service_definition::toggleSync::Request &resp)
{
    if (rqt.on)
        start_sync();
    else
        stop_sync();
    return true;
}

void SYNCDriver::start_sync()
{
    if (m_stop_sync_atomic)
        return;
    m_stop_sync_atomic = true;
    m_sync_thread = std::thread(&SYNCDriver::sync, this, m_loop_rate);
}

void SYNCDriver::stop_sync()
{
    m_stop_sync_atomic = false;
    if (m_sync_thread.joinable())
    {
        m_sync_thread.join();
    }
}

void SYNCDriver::sync(const double &loop_rate) const
{

    ros::Rate r(loop_rate);

    while (ros::ok())
    {
        if (!m_stop_sync_atomic)
        {
            return;
        }

        m_master->send_sync();
        r.sleep();
    }
}
