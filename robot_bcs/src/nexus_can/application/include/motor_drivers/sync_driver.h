#ifndef SYNC_DRIVER_H_
#define SYNC_DRIVER_H_
#include <string>
#include <master.h>
#include <ros/ros.h>
#include "message.h"
#include <thread>
#include <nexus_action_service_definition/toggleSync.h>

class SYNCDriver
{
public:
    explicit SYNCDriver(ros::NodeHandle &nh, double loop_rate, std::shared_ptr<kaco::Master> master);
    ~SYNCDriver();

    void start_sync();
    void stop_sync();

private:
    bool syncToggleCB(nexus_action_service_definition::toggleSync::Request &rqt, nexus_action_service_definition::toggleSync::Request &resp);

    ros::ServiceServer m_sync_toggle_service;

    ros::NodeHandle &m_nh;

    std::shared_ptr<kaco::Master> m_master;

    std::thread m_sync_thread;

    double m_loop_rate;
    void sync(const double &loop_rate) const;

    std::atomic_bool m_stop_sync_atomic;
};

#endif