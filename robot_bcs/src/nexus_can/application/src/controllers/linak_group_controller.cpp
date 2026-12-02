#include "controllers/linak_group_controller.h"

LINAKGroupController::LINAKGroupController(ros::NodeHandle &nh, ros::NodeHandle &pnh, const string_key_map_type &trajectory_map) : ControllerBase(nh, pnh), m_trajectory_map(trajectory_map)
{
}

LINAKGroupController::~LINAKGroupController() {}

void LINAKGroupController::setDisabled(bool d)
{
    m_disabled = d;
}
