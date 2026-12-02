#include "priority_selector.h"

PrioritySelector::PrioritySelector() {}

PrioritySelector::~PrioritySelector()
{
    if (time_count_thread.joinable())
        time_count_thread.join();
}

void PrioritySelector::initialize(int num)
{
    num_cameras = num;
    idle_times.resize(num);
    last_update.resize(num, 0);
    idle.resize(num, false);

    m_state_string = std::to_string(-1);
    m_received_first = false;
    m_high_prio_initialized = false;

    threshold = 2.0;

    for (int i = 0; i < num_cameras; i++)
    {
        idle_times[i] = ros::Time::now().toSec();
    }

    time_count_thread = std::thread(&PrioritySelector::time, this);

    ROS_INFO("PrioritySelector Initialized!");
}

std::string PrioritySelector::getStatusString()
{
    std::lock_guard<std::mutex> scoped_lock(time_count_mutex);
    return m_state_string;
}

void PrioritySelector::time()
{
    ros::Rate r(20);

    while (ros::ok())
    {
        if (time_count_mutex.try_lock())
        {
            bool any_active = false;
            for (int i = 0; i < num_cameras; i++)
            {
                idle_times[i] = ros::Time::now().toSec() - last_update[i];

                if (idle_times[i] > threshold)
                {
                    idle[i] = true;
                }
                else
                {
                    idle[i] = false;
                    any_active = true;
                }
            }

            time_count_mutex.unlock();

            if (!any_active && m_received_first)
            {
                m_state_string = std::to_string(-1);
                ROS_FATAL_THROTTLE(0.5, "Non of the camera streams are active!");
            }
            else if (!any_active && !m_received_first)
            {
                m_state_string = std::to_string(-1);
                ROS_WARN_THROTTLE(0.5, "Have never received any data!");
            }
        }

        r.sleep();
    }
}

void PrioritySelector::updateTime(const ros::Time &now, int priority)
{
    if (priority >= num_cameras)
    {
        throw std::runtime_error("bad priority..");
    }

    if (priority == num_cameras - 1)
    {
        m_high_prio_initialized = true;
    }

    m_received_first = true;

    {
        std::lock_guard<std::mutex> scoped_lock(time_count_mutex);
        last_update[priority] = now.toSec();
        idle[priority] = false;
    }
}

int PrioritySelector::getPriority()
{
    {
        std::lock_guard<std::mutex> scoped_lock(time_count_mutex);
        for (int i = num_cameras - 1; i >= 0; i--)
        {
            if (!idle[i])
            {
                m_state_string = std::to_string(i);
                return i;
            }
        }
    }
    throw std::logic_error("getPriority should never not find a stream to give!");
}
