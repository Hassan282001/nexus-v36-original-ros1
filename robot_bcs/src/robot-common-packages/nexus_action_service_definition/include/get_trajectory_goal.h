#ifndef GET_TRAJECTORY_GOAL_H_
#define GET_TRAJECTORY_GOAL_H_

#include <nexus_action_service_definition/TrajectoryGoal.h>
#include <nexus_action_service_definition/floatArray.h>
#include <nexus_action_service_definition/floatArrays.h>
#include "action_service_utility.h"
#include <ros/ros.h>

namespace action_service_trajectory
{
nexus_action_service_definition::TrajectoryGoal getGoal(const double x,
                                                        const double y,
                                                        const double z,
                                                        const double parabolic_offset,
                                                        const double projection_time,
                                                        const nexus_action_service_definition::floatArrays& control_points,
                                                        const std::vector<double>& max_acceleration,
                                                        const std::vector<double>& max_velocity,
                                                        const double max_gripper_acceleration,
                                                        const uint8_t seq,
                                                        const uint8_t profile,
                                                        const bool open_gripper = false,
                                                        const double time_open_gripper_offset_percentage = 0.0,
                                                        const double time_close_gripper_offset = 0.0,
                                                        const bool use_blow = false,
                                                        const double time_blow_offset = 0.0,
                                                        const double blow_time = 0.0,
                                                        const bool collision_avoidance = true,
                                                        const double wait_time_thread_pad = 0.1,
                                                        const bool check_working_area = true,
                                                        const uint16_t resolution = 15,
                                                        const uint16_t twist_resolution = 8,
                                                        const double gripper_pad = 0.0,
                                                        const double gripper_target = 0.0,
                                                        const std::vector<double>& twist_base = std::vector<double>({0,0,0,0,0,0}),
                                                        const bool dry_run = false,
                                                        const bool exhaustive_debug = false,
                                                        const bool time_debug = false,
                                                        const bool publish_termination_time = false,
                                                        const bool trigger_gripper = false,
                                                        const double go_up_height_x = 0,
                                                        const double go_up_height_y = 0,
                                                        const double go_up_height_z = 0,
                                                        const int go_up_resolution = 15,
                                                        const bool final_duration = false,
                                                        const double& total_duration = 0,
                                                        const double& spline_duration = 0,
                                                        std::string target_class = "",
                                                        uint32_t target_id = -1);

    void printTrajectoryGoal(const nexus_action_service_definition::TrajectoryGoal &goal);

}
#endif
