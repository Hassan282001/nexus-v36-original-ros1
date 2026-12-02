#ifndef PRIORITY_SELECTOR_H_
#define PRIORITY_SELECTOR_H_

#include <ros/ros.h>
#include <thread>
#include <chrono>
#include <mutex>
#include <string>

class PrioritySelector
{
private:
    int num_cameras;
    std::vector<double> idle_times;
    std::vector<double> last_update;
    std::vector<bool> idle;
    std::thread time_count_thread;
    std::mutex time_count_mutex;
    void time();
    double threshold;
    std::atomic_bool m_received_first;

public:
    PrioritySelector();
    ~PrioritySelector();
    std::string getStatusString();
    std::string m_state_string;

    void initialize(int num);
    void updateTime(const ros::Time &now, int priority);
    int getPriority();

    bool m_high_prio_initialized;
};
#endif