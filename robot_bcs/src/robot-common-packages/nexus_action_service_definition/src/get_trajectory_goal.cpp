#include "get_trajectory_goal.h"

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
                                                        const bool open_gripper,
                                                        const double time_open_gripper_offset_percentage,
                                                        const double time_close_gripper_offset,
                                                        const bool use_blow,
                                                        const double time_blow_offset ,
                                                        const double blow_time,
                                                        const bool collision_avoidance ,
                                                        const double wait_time_thread_pad,
                                                        const bool check_working_area ,
                                                        const uint16_t resolution ,
                                                        const uint16_t twist_resolution ,
                                                        const double gripper_pad,
                                                        const double gripper_target,
                                                        const std::vector<double>& twist_base,
                                                        const bool dry_run ,
                                                        const bool exhaustive_debug ,
                                                        const bool time_debug,
                                                        const bool publish_termination_time ,
                                                        const bool trigger_gripper,
                                                        const double go_up_height_x,
                                                        const double go_up_height_y,
                                                        const double go_up_height_z,
                                                        const int go_up_resolution,
                                                        const bool final_duration,
                                                        const double& total_duration,
                                                        const double& spline_duration,
                                                        std::string target_class,
                                                        uint32_t target_id)
{

    nexus_action_service_definition::TrajectoryGoal goal;
    goal.x = x;
    goal.y = y;
    goal.z = z;
    goal.parabolic_offset = parabolic_offset;
    goal.resolution = resolution;
    goal.twist_resolution = twist_resolution;
    goal.gripper_pad = gripper_pad;
    goal.gripper_target = gripper_target;
    goal.twist_base = twist_base;
    goal.projection_time = projection_time;
    goal.control_points = control_points;
    goal.max_acceleration = max_acceleration;
    goal.max_velocity = max_velocity;
    goal.max_gripper_acceleration = max_gripper_acceleration;
    goal.collision_avoidance = collision_avoidance;
    goal.wait_time_thread_pad = wait_time_thread_pad;
    goal.check_working_area = check_working_area;
    goal.sequence = seq;
    goal.profile = profile;
    goal.dry_run = dry_run;
    goal.exhaustive_debug = exhaustive_debug;
    goal.time_debug = time_debug;
    goal.publish_termination_time = publish_termination_time;
    goal.trigger_gripper = trigger_gripper;
    goal.time_gripper_offset = time_close_gripper_offset;
    goal.go_up_height_x = go_up_height_x;
    goal.go_up_height_y = go_up_height_y;
    goal.go_up_height_z = go_up_height_z;
    goal.go_up_resolution = go_up_resolution;
    goal.open_gripper = open_gripper;
    goal.time_open_gripper_offset_percentage = time_open_gripper_offset_percentage;
    goal.use_blow = use_blow;
    goal.time_blow_offset = time_blow_offset;
    goal.blow_time = blow_time;
    goal.final_duration = final_duration;
    goal.total_duration = total_duration;
    goal.spline_duration = spline_duration;
    goal.target_class = target_class;
    goal.target_id = target_id;
    return goal;

}

void printTrajectoryGoal(const nexus_action_service_definition::TrajectoryGoal &goal)
{

    std::vector<double> twist = goal.twist_base;

    std::string twist_string;

    if (!twist.size())
    {
        twist_string = "<empty>";
    }
    else
    {
        assert(twist.size() == 6);
        twist_string = std::to_string(twist[0]) + " " + std::to_string(twist[1]) + " " + std::to_string(twist[2]) + " " + std::to_string(twist[3]) + " " + std::to_string(twist[4]) + " " + std::to_string(twist[5]);
    }

    ROS_INFO("Trajectory Goal:\n \
            x: %f \n \
            y: %f \n \
            z: %f \n \
            parabolic_offset: %f \n \
            resolution %d \n \
            twist_resolution %d \n \
            gripper_pad %f \n \
            gripper_target %f \n \
            twist_base %s \n \
            projection_time %f \n \
            max_acceleration %f %f %f \n \
            max_velocity %f %f %f \n \
            max_gripper_acceleration %f \n \
            collision_avoidance %u \n \
            wait_time_thread_pad %f \n \
            check_working_area %d \n \
            sequence %s \n \
            profile %s \n \
            dry_run %d \n \
            exhaustive_debug %d \n \
            time_debug %d \n \
            publish_termination_time %d \n \
            trigger_gripper %d \n \
            time_gripper_offset %f \n \
            go_up_height_x %f \n \
            go_up_height_y %f \n \
            go_up_height_z %f \n \
            go_up_resolution %d \n \
            open_gripper %d \n \
            time_open_gripper_offset_percentage %f \n \
            use_blow %d \n \
            time_blow_offset %f \n \
            blow_time %f \n \
            final_duration %d \n \
            total_duration %f \n \
            spline_duration %f \n \
            " ,
                goal.x ,
                goal.y ,
                goal.z ,
                goal.parabolic_offset ,
                goal.resolution ,
                goal.twist_resolution,
                goal.gripper_pad ,
                goal.gripper_target,
                twist_string.c_str(),
                goal.projection_time ,
                goal.max_acceleration[0] ,goal.max_acceleration[1] ,goal.max_acceleration[2] ,
                goal.max_velocity[0] , goal.max_velocity[1] ,goal.max_velocity[2] ,
                goal.max_gripper_acceleration ,
                goal.collision_avoidance,
                goal.wait_time_thread_pad ,
                goal.check_working_area ,
                SequenceToString(goal.sequence).c_str(),
                ProfileToString(goal.profile).c_str(),
                goal.dry_run ,
                goal.exhaustive_debug ,
                goal.time_debug,
                goal.publish_termination_time,
                goal.trigger_gripper ,
                goal.time_gripper_offset,
                goal.go_up_height_x,
                goal.go_up_height_y,
                goal.go_up_height_z,
                goal.go_up_resolution,
                goal.open_gripper,
                goal.time_open_gripper_offset_percentage,
                goal.use_blow,
                goal.time_blow_offset,
                goal.blow_time,
                goal.final_duration,
                goal.total_duration,
                goal.spline_duration
                );
}

}
