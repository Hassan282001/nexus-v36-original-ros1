#ifndef ONESTEP_CONTROLLER_H_
#define ONESTEP_CONTROLLER_H_

#include "controller.h"

class OneStepController : Controller
{
public:
    OneStepController(ros::NodeHandle &, ros::NodeHandle &);
    ~OneStepController();

    void controlThread();

    void waitForSources();

    bool isShutdown() { return m_shutdown; }

private:
    std::atomic_bool m_sources_found;
    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;

    std::thread m_control_thread;
    std::atomic_bool m_control_thread_boolean;
};

#endif