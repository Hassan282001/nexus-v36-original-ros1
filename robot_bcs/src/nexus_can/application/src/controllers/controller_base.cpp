#include "controllers/controller_base.h"

ControllerBase::ControllerBase(ros::NodeHandle &nh, ros::NodeHandle &pnh)
    : m_nh(nh), m_pnh(pnh)
{
}

ControllerBase::~ControllerBase() {}
