#ifndef CONTROLLER_RECONFIGURE_H_
#define CONTROLLER_RECONFIGURE_H_

#include "controller.h"

void Controller::use_gripper_cb(bool value)
{
    m_use_gripper = value;
}

void Controller::useBlowCB(bool value)
{
    m_use_blow = value;
}

void Controller::go_up_height_z_CB(double value)
{
    m_go_up_height_z = value;
}

void Controller::projectionTimeCB(double value)
{
    m_projection_time = value;
}

void Controller::timeGripperOffsetCB(double value)
{
    m_time_gripper_offset = value;
}

void Controller::timeOpenGripperOffsetCB(double value)
{
    m_time_open_gripper_offset = value;
}


#endif
