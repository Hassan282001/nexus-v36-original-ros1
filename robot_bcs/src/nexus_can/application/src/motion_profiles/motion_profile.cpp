#include "motion_profiles/motion_profiles.h"

MotionProfile::MotionProfile(ros::NodeHandle &nh, ros::NodeHandle &pnh, std::shared_ptr<kaco::Device> device, const double &loop_rate)
    : m_nh(nh), m_pnh(pnh), m_device(device), m_loop_rate(loop_rate)
{
    m_bridge = std::make_shared<kaco::Bridge>();
}

MotionProfile::~MotionProfile() {}