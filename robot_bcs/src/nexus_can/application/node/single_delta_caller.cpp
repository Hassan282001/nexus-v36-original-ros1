#include "frontend/trajectory_caller.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "single_axis_caller");
    ros::NodeHandle nh, pnh("~");

    bool verbose;
    pnh.param<bool>("verbose", verbose, true);

    TrajectoryCaller tc(nh, pnh);
    tc.readParams();
    bool ret = tc.connect();

    if (!ret)
    {
        ROS_ERROR("Failed to connect to %s delta", tc.delta_name.c_str());
        return 0;
    }
    else
    {
        ROS_INFO("Trajectory Caller has connected to %s delta", tc.delta_name.c_str());
    }

    ros::AsyncSpinner spinner(0);
    spinner.start();

    std::vector<Vec3> points;
    points.push_back(Vec3(tc.x, tc.y, tc.z));

    std::vector<double> gripper_points;
    gripper_points.push_back(tc.gripper_target);

    std::vector<nexus_action_service_definition::TrajectoryGoal> goals = tc.getGoals(points, gripper_points);

    nexus_action_service_definition::TrajectoryGoal goal = goals[0];

    if (verbose)
    {
        action_service_trajectory::printTrajectoryGoal(goal);
    }

    if (tc.user_input)
    {
        ROS_INFO("send? Press y ");
        char input;
        std::cin >> input;
        if (!(input == 'y'))
        {
            return 0;
        }
    }

    if (goal.trigger_gripper)
    {
        nexus_action_service_definition::GripperGoal goal_gripper;
        goal_gripper.close = false;
        tc.m_gripper_client->sendGoal(goal_gripper);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    auto start = std::chrono::high_resolution_clock::now();
    tc.sendAndWait(goal);

    double error;
    error = pow(tc.delta_pose->x - tc.tx_final, 2) + pow(tc.delta_pose->y - tc.ty_final, 2) + pow(tc.delta_pose->z - tc.tz_final, 2);
    error = pow(error, 0.5);

    if (tc.delta_pose.has_value() && verbose && (!goal.dry_run))
        ROS_ERROR_STREAM("err: " << error);

    if (error > 0.03 && (!goal.dry_run) && (!(goal.sequence == nexus_action_service_definition::TrajectoryGoal::TYPE_GRIPPER_ONLY)))
    {
        ROS_ERROR("Failed to Move!");
    }

    return 0;
}
