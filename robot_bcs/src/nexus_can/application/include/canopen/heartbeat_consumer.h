#ifndef HEARTBEAT_CONSUMER_H_
#define HEARTBEAT_CONSUMER_H_

#include "device.h"
#include "core.h"
#include <iostream>
#include "utility/timepoint.h"
#include <boost/chrono.hpp>

#include <boost/thread/mutex.hpp>
#include <boost/thread/thread.hpp>

class DS402Node;

class HeartBeatConsumer
{

public:
    HeartBeatConsumer(kaco::Device &device, kaco::Core &core, uint8_t node_id, DS402Node &node);
    ~HeartBeatConsumer();

    bool setupHeartBeatProtocol(uint16_t time);

    void pulse();

private:
    kaco::Device &m_device;
    kaco::Core &m_core;
    uint8_t m_id;
    kaco::NMT::DeviceAliveCallback m_device_alive_callback_functional;

    uint16_t producer_heartbeat_time_;

    boost::mutex time_elapsed_mutex_;
    std::thread time_poll_thread_;
    std::chrono::steady_clock::time_point begin;
    int getDifference(const std::chrono::steady_clock::time_point &end);
    void time_poll_thread(std::promise<bool> &&p);
    boost::condition_variable cond_;
    int waitForFirst();
    DS402Node &m_node;
    std::atomic<bool> timepoll_bool;
};

#endif