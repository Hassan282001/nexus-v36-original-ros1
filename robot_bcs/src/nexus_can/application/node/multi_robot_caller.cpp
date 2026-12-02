#include <ros/ros.h>
#include "nexus_action_service_definition/TrajectoryAction.h"
#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <get_trajectory_goal.h>
#include "kinematics_constants.hpp"
#include "kinematics.hpp"
#include "abort_conditions.h"

double degree_to_rad(double degree)
{
    double rad = degree * M_PI / 180;
    return rad;
}

void get_xy_from_theta(double th, double scale, double &x, double &y)
{
    assert(scale <= 1.0);
    std::cout << "th " << th << ' ' << "scale " << scale << '\n';

    double radius = codian_td4_kinematics::getRadius(degree_to_rad(th));
    std::cout << "radius " << radius << '\n';
    radius *= scale;
    std::cout << "s radius " << radius << '\n';

    x = radius * cos(degree_to_rad(th));
    y = radius * sin(degree_to_rad(th));
}

void trajDone1Cb(const actionlib::SimpleClientGoalState &state, const nexus_action_service_definition::TrajectoryResultConstPtr &result)
{

    if (state == actionlib::SimpleClientGoalState::ABORTED)
    {
        ROS_WARN_STREAM("Aborted Left! " << _abort_conditions_.to_string(result->abort_condition));
    }
    else
    {
        ROS_INFO_STREAM("Success Left");
    }
}

void trajDone2Cb(const actionlib::SimpleClientGoalState &state, const nexus_action_service_definition::TrajectoryResultConstPtr &result)
{

    if (state == actionlib::SimpleClientGoalState::ABORTED)
    {
        ROS_WARN_STREAM("Aborted mid! " << _abort_conditions_.to_string(result->abort_condition));
    }
    else
    {
        ROS_INFO_STREAM("Success Mid");
    }
}

void trajDone3Cb(const actionlib::SimpleClientGoalState &state, const nexus_action_service_definition::TrajectoryResultConstPtr &result)
{

    if (state == actionlib::SimpleClientGoalState::ABORTED)
    {
        ROS_WARN_STREAM("Aborted right! " << _abort_conditions_.to_string(result->abort_condition));
    }
    else
    {
        ROS_INFO_STREAM("Success Right");
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "multi_robot_caller");
    ros::NodeHandle nh, pnh("~");

    double max_vel, max_acc, time, x1, y1, z1, x2, y2, z2, x3, y3, z3, parabolic_offset, gripper_pad, gripper_target, projection_time;
    double th1, th2, th3;
    double sc1, sc2, sc3;
    bool constant_time, exhaustive_debug, dry_run, user_input, collision_avoidance;
    int resolution;
    bool m_left, m_mid, m_right;
    std::string delta_name_1, delta_name_2, delta_name_3, profile, sequence;

    pnh.param<double>("max_vel", max_vel, 5.0);
    pnh.param<double>("max_acc", max_acc, 20.0);
    pnh.param<bool>("constant_time", constant_time, false);
    pnh.param<double>("time", time, 2.0);

    pnh.param<double>("x1", x1, 0);
    pnh.param<double>("y1", y1, 0);
    pnh.param<double>("z1", z1, -0.6);
    pnh.param<double>("th1", th1, 0.0);
    pnh.param<double>("sc1", sc1, 0.0);

    pnh.param<double>("x2", x2, 0);
    pnh.param<double>("y2", y2, 0);
    pnh.param<double>("z2", z2, -0.6);
    pnh.param<double>("th2", th2, 0.0);
    pnh.param<double>("sc2", sc2, 0.0);

    pnh.param<double>("x3", x3, 0);
    pnh.param<double>("y3", y3, 0);
    pnh.param<double>("z3", z3, -0.6);
    pnh.param<double>("th3", th3, 0.0);
    pnh.param<double>("sc3", sc3, 0.0);

    if (sc1 != 0)
        get_xy_from_theta(th1, sc1, x1, y1);
    if (sc2 != 0)
        get_xy_from_theta(th2, sc2, x2, y2);
    if (sc3 != 0)
        get_xy_from_theta(th3, sc3, x3, y3);

    pnh.param<bool>("left", m_left, true);
    pnh.param<bool>("mid", m_mid, true);
    pnh.param<bool>("right", m_right, true);

    pnh.param<int>("resolution", resolution, 15);

    pnh.param<std::string>("delta_name_1", delta_name_1, "left");
    pnh.param<std::string>("delta_name_2", delta_name_2, "mid");
    pnh.param<std::string>("delta_name_3", delta_name_3, "right");

    pnh.param<double>("parabolic_offset", parabolic_offset, 0.05);

    pnh.param<double>("gripper_pad", gripper_pad, 0.5);
    pnh.param<double>("gripper_target", gripper_target, 0.0);

    pnh.param<double>("projection_time", projection_time, 0.2);
    pnh.param<bool>("exhaustive_debug", exhaustive_debug, false);
    pnh.param<bool>("dry_run", dry_run, true);

    pnh.param<std::string>("profile", profile, "straight");
    pnh.param<bool>("user_input", user_input, true);
    pnh.param<std::string>("sequence", sequence, "move");

    pnh.param<bool>("collision_avoidance", collision_avoidance, true);

    std::vector<double> twist_base;
    twist_base.resize(6, 0);

    std::string action_server_name_left, action_server_name_mid, action_server_name_right;

    action_server_name_left = "left_delta_base_frame_trajectory_action";
    action_server_name_mid = "mid_delta_base_frame_trajectory_action";
    action_server_name_right = "right_delta_base_frame_trajectory_action";

    bool left_active = false;
    bool mid_active = false;
    bool right_active = false;

    std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>> ac_left;
    std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>> ac_mid;
    std::unique_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>> ac_right;

    if (m_left)
    {
        ROS_INFO("Connecting to.. %s", action_server_name_left.c_str());
        ac_left = std::make_unique<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>>(action_server_name_left, true);
        left_active = ac_left->waitForServer(ros::Duration(3)); // will wait for infinite time
        if (!left_active)
            throw std::runtime_error("failed to connect to left delta");
        ROS_INFO("Connected to Delta Action Server!");
    }

    if (m_mid)
    {
        ROS_INFO("Connecting to.. %s", action_server_name_mid.c_str());
        ac_mid = std::make_unique<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>>(action_server_name_mid, true);
        mid_active = ac_mid->waitForServer(ros::Duration(3)); // will wait for infinite time
        if (!mid_active)
            throw std::runtime_error("failed to connect to mid delta");

        ROS_INFO("Connected to Delta Action Server!");
    }

    if (m_right)
    {
        ROS_INFO("Connecting to.. %s", action_server_name_right.c_str());
        ac_right = std::make_unique<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>>(action_server_name_right, true);
        right_active = ac_right->waitForServer(ros::Duration(3)); // will wait for infinite time
        if (!right_active)
            throw std::runtime_error("failed to connect to right delta");

        ROS_INFO("Connected to Delta Action Server!");
    }

    nexus_action_service_definition::floatArrays control_points;
    double max_gripper_acceleration;
    std::vector<double> max_acc_vec = {max_acc, max_acc, max_acc};
    std::vector<double> max_vel_vec = {max_vel, max_vel, max_vel};

    nexus_action_service_definition::TrajectoryGoal goal1 = action_service_trajectory::getGoal(x1, y1, z1, parabolic_offset, projection_time, control_points, max_acc_vec, max_vel_vec, max_gripper_acceleration,
                                                                                               nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE,
                                                                                               nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT);

    nexus_action_service_definition::TrajectoryGoal goal2 = action_service_trajectory::getGoal(x2, y2, z2, parabolic_offset, projection_time, control_points, max_acc_vec, max_vel_vec, max_gripper_acceleration,
                                                                                               nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE,
                                                                                               nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT);

    nexus_action_service_definition::TrajectoryGoal goal3 = action_service_trajectory::getGoal(x3, y3, z3, parabolic_offset, projection_time, control_points, max_acc_vec, max_vel_vec, max_gripper_acceleration,
                                                                                               nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE,
                                                                                               nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT);

    goal1.dry_run = dry_run;
    goal2.dry_run = dry_run;
    goal3.dry_run = dry_run;

    if (profile == "straight")
    {
        goal1.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT;
        goal2.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT;
        goal3.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT;
    }
    else if (profile == "spline")
    {
        goal1.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE;
        goal2.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE;
        goal3.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE;
    }
    else if (profile == "parabolic")
    {
        goal1.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC;
        goal2.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC;
        goal3.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC;
    }
    else
    {
        ROS_ERROR("Invalid profile selected %s , will default to straight", profile.c_str());
        goal1.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT;
        goal2.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT;
        goal3.profile = nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT;
    }

    if (sequence == "move")
    {
        goal1.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;
        goal2.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;
        goal3.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;
    }
    else if (sequence == "move_gripper")
    {
        goal1.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE_GRIPPER;
        goal2.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE_GRIPPER;
        goal3.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE_GRIPPER;
    }
    else if (sequence == "gripper_only")
    {
        goal1.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_GRIPPER_ONLY;
        goal2.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_GRIPPER_ONLY;
        goal3.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_GRIPPER_ONLY;
    }
    else
    {
        ROS_ERROR("Invalid sequence %s selected, will default to straight", sequence.c_str());
        goal1.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;
        goal2.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;
        goal3.sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;
    }

    if (left_active)
    {
        ROS_INFO("Sending trajectory goal1:\n \
                    dry_run: %d \n \
                    exhaustive_debug: %d \n \
                    x: %f \n \
                    y: %f \n \ 
                    z: %f \n \
                    parabolic_offset: %f \n \
                    resolution_pull %d \n \
                    resolution_twist %d \n \
                    gripper_pad %f \n \
                    gripper_target %f \n \
                    twist_base %f %f %f %f %f %f \n \
                    projection_time %f \n \
                    max_acceleration %f \n \
                    max_velocity %f \n \
                    SEQUENCE %u \n \
                    PROFILE %u \n \ 
                    collision_avoidance %d \n \
                    ",
                 goal1.dry_run, goal1.exhaustive_debug, goal1.x, goal1.y, goal1.z, goal1.parabolic_offset, goal1.resolution, goal1.twist_resolution, goal1.gripper_pad, goal1.gripper_target,
                 goal1.twist_base[0], goal1.twist_base[1], goal1.twist_base[2], goal1.twist_base[3], goal1.twist_base[4], goal1.twist_base[5],
                 goal1.projection_time, goal1.max_acceleration[0], goal1.max_velocity[0], goal1.sequence, goal1.profile,
                 goal1.collision_avoidance);
    }

    if (mid_active)
    {
        ROS_INFO("Sending trajectory goal2:\n \
                    dry_run: %d \n \
                    exhaustive_debug: %d \n \
                    x: %f \n \
                    y: %f \n \ 
                    z: %f \n \
                    parabolic_offset: %f \n \
                    resolution_pull %d \n \
                    resolution_twist %d \n \
                    gripper_pad %f \n \
                    gripper_target %f \n \
                    twist_base %f %f %f %f %f %f \n \
                    projection_time %f \n \
                    max_acceleration %f \n \
                    max_velocity %f \n \
                    SEQUENCE %u \n \
                    PROFILE %u \n \ 
                    collision_avoidance %d \n \
                    ",
                 goal2.dry_run, goal2.exhaustive_debug, goal2.x, goal2.y, goal2.z, goal2.parabolic_offset, goal2.resolution, goal2.twist_resolution, goal2.gripper_pad, goal2.gripper_target,
                 goal2.twist_base[0], goal2.twist_base[1], goal2.twist_base[2], goal2.twist_base[3], goal2.twist_base[4], goal2.twist_base[5],
                 goal2.projection_time, goal2.max_acceleration[0], goal2.max_velocity[0], goal2.sequence, goal2.profile,
                 goal2.collision_avoidance);
    }

    if (right_active)
    {
        ROS_INFO("Sending trajectory goal3:\n \
                    dry_run: %d \n \
                    exhaustive_debug: %d \n \
                    x: %f \n \
                    y: %f \n \ 
                    z: %f \n \
                    parabolic_offset: %f \n \
                    resolution_pull %d \n \
                    resolution_twist %d \n \
                    gripper_pad %f \n \
                    gripper_target %f \n \
                    twist_base %f %f %f %f %f %f \n \
                    projection_time %f \n \
                    max_acceleration %f \n \
                    max_velocity %f \n \
                    SEQUENCE %u \n \
                    PROFILE %u \n \ 
                    collision_avoidance %d \n \
                    ",
                 goal3.dry_run, goal3.exhaustive_debug, goal3.x, goal3.y, goal3.z, goal3.parabolic_offset, goal3.resolution, goal3.twist_resolution, goal3.gripper_pad, goal3.gripper_target,
                 goal3.twist_base[0], goal3.twist_base[1], goal3.twist_base[2], goal3.twist_base[3], goal3.twist_base[4], goal3.twist_base[5],
                 goal3.projection_time, goal3.max_acceleration[0], goal3.max_velocity[0], goal3.sequence, goal3.profile,
                 goal3.collision_avoidance);
    }

    if (user_input)
    {
        ROS_INFO("send? Press y ");
        char input;
        std::cin >> input;
        if (!(input == 'y'))
        {
            return 0;
        }
        if (left_active)
        {
            ac_left->sendGoal(goal1,
                              boost::bind(&trajDone1Cb, _1, _2));
        }

        if (mid_active)
        {
            ac_mid->sendGoal(goal2,
                             boost::bind(&trajDone2Cb, _1, _2));
        }

        if (right_active)
        {
            ac_right->sendGoal(goal3,
                               boost::bind(&trajDone3Cb, _1, _2));
        }
        if (left_active)
            ac_left->waitForResult(ros::Duration(0));
        if (mid_active)
            ac_mid->waitForResult(ros::Duration(0));
        if (right_active)
            ac_right->waitForResult(ros::Duration(0));
    }

    return 0;
}