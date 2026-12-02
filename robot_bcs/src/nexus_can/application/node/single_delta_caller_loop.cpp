#include "frontend/trajectory_caller.h"

namespace fs = boost::filesystem;

std::string getFullPath(std::string parent, std::string filename)
{
    fs::path dir(parent);
    std::string name = filename;
    fs::path file(name);
    fs::path full_path = dir / file;
    return full_path.string();
}

void gripCommand(TrajectoryCaller tc, bool close)
{

    nexus_action_service_definition::GripperGoal goal;
    goal.close = close;
    tc.m_gripper_client->sendGoal(goal);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "single_axis_caller_loop");
    ros::NodeHandle nh, pnh("~");
    TrajectoryCaller tc(nh, pnh);
    tc.readParams();
    if (!tc.connect()){
      ROS_ERROR("Failed to connect to %s delta", tc.delta_name.c_str());
      return 1;
    }

    ros::AsyncSpinner spinner(0);
    spinner.start();

    std::vector<Vec3> points;
    std::vector<double> gripper_points;

    points.push_back(Vec3(0, 0, -0.58));
    gripper_points.push_back(0);

    if (tc.provided_points)
    {
        for (int i = 0; i < tc.x_points.size(); i++)
        {
            points.push_back(Vec3(tc.x_points[i], tc.y_points[i], tc.depth));
            gripper_points.push_back(0);
        }
    }
    else
    {
        int n = 75;
        getRandomPoints(points, n, tc.depth);
        getRandomGripperPoints(gripper_points, n);
    }

    std::vector<nexus_action_service_definition::TrajectoryGoal> goals = tc.getGoals(points, gripper_points);

    int i = 0;
    int total_count = 0;
    bool record_differences_and_error;

    pnh.param<bool>("record_differences_and_error", record_differences_and_error, false);
    std::string differences_file;

    bool close_gripper;
    pnh.param<bool>("close_gripper", close_gripper, false);

    if (record_differences_and_error)
    {
        assert(pnh.hasParam("differences_folder"));
        std::string differences_folder;
        pnh.getParam("differences_folder", differences_folder);

        if (!file_exists(differences_folder))
            fs::create_directories(differences_folder);

        differences_file = getFullPath(differences_folder, "difference.txt");
        std::cout << "writing to difference file " << differences_file << '\n';
    }

    std::ofstream myfiledifferences;

    if (record_differences_and_error)
    {
        myfiledifferences.open(differences_file, std::ofstream::out);
    }

    double total_distance = 0;
    int total_moves = 0;
    while (ros::ok())
    {

        if ((total_moves == tc.total_moves) && tc.stop_at_total)
        {
            return 0;
        }

        if (i == goals.size())
            i = 0;

        ROS_INFO("Index %d ", i);
        action_service_trajectory::printTrajectoryGoal(goals[i]);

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

        if (tc.sleep_between)
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        tc.sendAndWait(goals[i]);

        if (goals[i].trigger_gripper && (goals[i].profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP 
                                      || goals[i].profile == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP))
        {
            gripCommand(tc, false);
            std::this_thread::sleep_for(std::chrono::milliseconds(70));
        }

        if (total_moves == 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(250));

        if (tc.delta_pose.has_value() && record_differences_and_error && !(total_moves == 0))
        {
            double distance;
            distance = pow(tc.delta_pose->x - tc.tx_final, 2) + pow(tc.delta_pose->y - tc.ty_final, 2) + pow(tc.delta_pose->z - tc.tz_final, 2);

            std::cout << "distance " << distance << '\n';

            total_distance += distance;
            std::string data;
            data = std::to_string(tc.tx_final) + " " + std::to_string(tc.ty_final) + " " + std::to_string(tc.tz_final) + " > " +
                   std::to_string(tc.delta_pose->x) + " " + std::to_string(tc.delta_pose->y) + " " + std::to_string(tc.delta_pose->z) + " > " + std::to_string(distance) + " : " + std::to_string(total_distance) + '\n';

            myfiledifferences << data;
        }

        i++;
        total_moves++;
    }

    if (record_differences_and_error)
    {
        myfiledifferences.close();
    }

    return 0;
}
