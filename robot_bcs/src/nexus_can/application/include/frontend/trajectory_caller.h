#include <ros/ros.h>
#include "nexus_action_service_definition/TrajectoryAction.h"
#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <vec_types/vec.h>
#include <thread>
#include <kinematics.hpp>
#include <random>
#include "nexus_action_service_definition/GripperAction.h"
#include <optional>
#include <geometry_msgs/Point.h>
#include <boost/filesystem.hpp>
#include "sys/stat.h"
#include "get_trajectory_goal.h"
#include "abort_conditions.h"
#include "random_utility.hpp"
using namespace nexus_utility;

namespace fs = boost::filesystem;

inline bool file_exists(const std::string &name)
{
    struct stat buffer;
    return (stat(name.c_str(), &buffer) == 0);
}

void getRandomPoints(std::vector<Vec3> &points, int n, double depth)
{

    points.clear();
    for (size_t i = 0; i < n; i++)
    {
        double angle = fRand(0, 2 * M_PI);
        double radius = codian_td4_kinematics::getRadius(angle);
        double scale = fRand(0, 0.7);

        double x = scale * radius * cos(angle);
        double y = scale * radius * sin(angle);
        points.push_back(Vec3(x, y, depth));
    }
}

void getRandomGripperPoints(std::vector<double> &gripper_points, int n)
{
    gripper_points.clear();
    for (size_t i = 0; i < n; i++)
    {
        double angle = fRand(-M_PI / 2, M_PI / 2);
        gripper_points.push_back(angle);
    }
}

class TrajectoryCaller
{
private:
    ros::NodeHandle &nh;
    ros::NodeHandle &pnh;

public:
    int total_moves;
    bool stop_at_total;
    bool sleep_between;

    double max_vel;
    double max_acc;
    bool constant_time;
    double time;
    int resolution;
    int twist_resolution;
    std::string delta_name;
    double parabolic_offset;
    double gripper_pad;
    double gripper_target;
    double projection_time;
    bool exhaustive_debug;
    bool time_debug;
    bool dry_run;
    double twist_x, twist_y;
    std::string profile;
    uint8_t PROFILE;
    bool user_input;
    std::string sequence;
    uint8_t SEQUENCE;
    double max_gripper_acceleration;
    double wait_time_thread_pad;
    double x, y, z;
    bool check_working_area;
    bool provided_points;
    double tx_spline, ty_spline, tz_spline;
    double tx_final, ty_final, tz_final;
    double time_open_gripper_offset_percentage;
    double time_gripper_offset;
    bool open_gripper;
    bool final_duration;
    bool use_blow;
    double time_blow_offset;
    double blow_time;

    bool publish_termination_time;
    bool trigger_gripper;
    bool collision_avoidance;

    double go_up_height_x;
    double go_up_height_y;
    double go_up_height_z;

    int go_up_resolution;

    std::optional<geometry_msgs::Point> delta_pose;
    ros::Subscriber m_delta_sub;
    ros::Publisher m_target_pub;
    double depth;

    std::vector<double> twist_base;

    XmlRpc::XmlRpcValue x_points;
    XmlRpc::XmlRpcValue y_points;
    XmlRpc::XmlRpcValue z_points;
    std::vector<double> depth_list;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>> ac;
    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::GripperAction>> m_gripper_client;

    TrajectoryCaller(ros::NodeHandle &n, ros::NodeHandle &pn) : nh(n), pnh(pn)
    {
        m_delta_sub = nh.subscribe("delta_topic", 1, &TrajectoryCaller::deltaCb, this);
        m_target_pub = nh.advertise<geometry_msgs::Point>("current_target", 1);
    }

    bool connect()
    {

        std::string action_server_name;
        std::string gripper_server_name;
        
        std::vector<std::string> possible_delta_names = {"left", "mid", "right"};

        for (auto& c : delta_name){
            c = (char)tolower(c);
        }

        if (std::find(possible_delta_names.begin(), possible_delta_names.end(), delta_name) != possible_delta_names.end()){
            action_server_name = delta_name + "_delta_base_frame_trajectory_action";
            gripper_server_name = delta_name + "_gripper_action";
        }
        else
        {
            std::string list_names = "";
            for (std::string s : possible_delta_names){
                list_names += s + ", ";
            }
            list_names = list_names.substr(0, list_names.size()-2);

            ROS_ERROR("Invalid delta name %s. Possible names are: %s", delta_name.c_str(), list_names.c_str());
            return 0;
        }

        ROS_INFO("[TrajectoryCaller]: %s: Connecting to Gripper Action Server...", delta_name.c_str());
        m_gripper_client = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::GripperAction>>(gripper_server_name, true);
        m_gripper_client->waitForServer();
        ROS_INFO("[TrajectoryCaller]: %s: Connected to Gripper Action Server", delta_name.c_str());

        ROS_INFO("[TrajectoryCaller]: %s: Connecting to Delta Action Server...", delta_name.c_str());
        bool ac_res = false;
        ac = std::make_shared<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>>(action_server_name, true);
        ac_res = ac->waitForServer(ros::Duration(5));
        if (ac_res){
          ROS_INFO("[TrajectoryCaller]: %s: Connected to Delta Action Server", delta_name.c_str());
        }else{
          ROS_ERROR("[TrajectoryCaller]: %s: Failed to connect to Delta Action Server", delta_name.c_str());
        }
        return ac_res;
    }

    void deltaCb(const geometry_msgs::PointConstPtr &msg)
    {
        delta_pose = std::make_optional(*msg);
    }

    void readParams()
    {
        pnh.param<bool>("provided_points", provided_points, false);

        if (provided_points)
        {

            if (!pnh.getParam("x_points", x_points))
                ROS_ERROR("Still failed...");
            ROS_ASSERT(x_points.getType() == XmlRpc::XmlRpcValue::TypeArray);

            for (int32_t i = 0; i < x_points.size(); ++i)
            {
                ROS_ASSERT(x_points[i].getType() == XmlRpc::XmlRpcValue::TypeDouble);
            }

            if (!pnh.getParam("y_points", y_points))
                ROS_ERROR("Still failed...");
            ROS_ASSERT(y_points.getType() == XmlRpc::XmlRpcValue::TypeArray);

            for (int32_t i = 0; i < y_points.size(); ++i)
            {
                ROS_ASSERT(y_points[i].getType() == XmlRpc::XmlRpcValue::TypeDouble);
            }

            if (!pnh.getParam("z_points", z_points))
                ROS_ERROR("Still failed...");
            ROS_ASSERT(z_points.getType() == XmlRpc::XmlRpcValue::TypeArray);

            for (int32_t i = 0; i < z_points.size(); ++i)
            {
                ROS_ASSERT(z_points[i].getType() == XmlRpc::XmlRpcValue::TypeDouble);
            }

            ROS_ASSERT(x_points.size());
            ROS_ASSERT(y_points.size());
            ROS_ASSERT(z_points.size());

            ROS_ASSERT(z_points.size() == y_points.size());
            ROS_ASSERT(x_points.size() == y_points.size());
            ROS_INFO("Read in manual points!");
        }

        pnh.param<double>("max_vel", max_vel, 5.0);
        pnh.param<double>("max_acc", max_acc, 20.0);
        pnh.param<bool>("constant_time", constant_time, false);
        pnh.param<double>("time", time, 2.0);
        pnh.param<bool>("sleep_between", sleep_between, false);

        pnh.param<int>("resolution", resolution, 15);
        pnh.param<int>("twist_resolution", twist_resolution, 8);
        pnh.param<bool>("collision_avoidance", collision_avoidance, true);
        pnh.param<std::string>("delta_name", delta_name, "mid");

        pnh.param<double>("parabolic_offset", parabolic_offset, 0.05);

        pnh.param<double>("gripper_pad", gripper_pad, 0.5);
        pnh.param<double>("gripper_target", gripper_target, 0.0);

        pnh.param<double>("projection_time", projection_time, 0.2);
        pnh.param<bool>("exhaustive_debug", exhaustive_debug, false);
        pnh.param<bool>("time_debug", time_debug, false);
        pnh.param<bool>("dry_run", dry_run, false);

        pnh.param<double>("max_gripper_acceleration", max_gripper_acceleration, 20);
        pnh.param<double>("twist_x", twist_x, 0.03);
        pnh.param<double>("twist_y", twist_y, 0.0);

        pnh.param<bool>("publish_termination_time", publish_termination_time, false);

        pnh.param<bool>("trigger_gripper", trigger_gripper, false);

        pnh.param<double>("go_up_height_x", go_up_height_x, 0);
        pnh.param<double>("go_up_height_y", go_up_height_y, 0);
        pnh.param<double>("go_up_height_z", go_up_height_z, 0);

        pnh.param<int>("go_up_resolution", go_up_resolution, 15);
        pnh.param<std::string>("profile", profile, "straight");
        pnh.param<double>("time_gripper_offset", time_gripper_offset, 0.0);
        pnh.param<double>("time_open_gripper_offset_percentage", time_open_gripper_offset_percentage, 0.0);
        
        pnh.param<bool>("open_gripper", open_gripper, false);
        pnh.param<bool>("final_duration", final_duration, false);

        if (profile == "straight")
            PROFILE = nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT;
        else if (profile == "spline")
            PROFILE = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE;
        else if (profile == "spline_up")
            PROFILE = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP;   
        else if (profile == "spline_twist")
            PROFILE = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST;   
        else if (profile == "spline_twist_up")
            PROFILE = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP;        
        else if (profile == "parabolic")
            PROFILE = nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC;
        else if (profile == "parabolic_twist")
            PROFILE = nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST;

        if (PROFILE == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP)
        {
            resolution = 13;    
        }
        else if (PROFILE == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP)
        {
            resolution = 8;
            twist_resolution = 4;
        }   

        int add_to_spline_resolution;
        pnh.param<int>("add_to_spline_resolution", add_to_spline_resolution, 0);

        resolution += add_to_spline_resolution;
        
        pnh.param<std::string>("sequence", sequence, "move");

        if (sequence == "move")
            SEQUENCE = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;
        else if (sequence == "move_gripper")
            SEQUENCE = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE_GRIPPER;
        else if (sequence == "gripper_only")
            SEQUENCE = nexus_action_service_definition::TrajectoryGoal::TYPE_GRIPPER_ONLY;
        else
            SEQUENCE = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;

        pnh.param<bool>("user_input", user_input, true);

        pnh.param<double>("wait_time_thread_pad", wait_time_thread_pad, 0.1);
        pnh.param<double>("depth", depth, -0.8);

        pnh.param<double>("x", x, 0.0);
        pnh.param<double>("y", y, 0.0);
        pnh.param<double>("z", z, -0.58);

        pnh.param<bool>("check_working_area", check_working_area, true);

        pnh.param<int>("total_moves", total_moves, 100);
        pnh.param<bool>("stop_at_total", stop_at_total, false);

        if (std::abs(twist_x) > 1e-3 || std::abs(twist_y) > 1e-3)
        {
            twist_base.resize(6, 0);

            twist_base[3] = twist_x;
            twist_base[4] = twist_y;
        }

        pnh.param<bool>("use_blow", use_blow, false);
        pnh.param<double>("time_blow_offset", time_blow_offset, 0.1);
        pnh.param<double>("blow_time", blow_time, 0.2);

    }

    void trajDoneCb(const actionlib::SimpleClientGoalState &state, const nexus_action_service_definition::TrajectoryResultConstPtr &result)
    {
        if (result->abort_condition == _abort_conditions_.AXIS_NOT_ENABLED)
        {
            ROS_ERROR("AXIS NOT ENABLED!");
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (state == actionlib::SimpleClientGoalState::ABORTED)
        {
            ROS_ERROR("[Controller]: Trajectory Aborted!: %s", _abort_conditions_.to_string(result->abort_condition).c_str());
        }
        else
        {
            tx_spline = result->tx_spline;
            ty_spline = result->ty_spline;
            tz_spline = result->tz_spline;

            tx_final = result->tx_final;
            ty_final = result->ty_final;
            tz_final = result->tz_final;
        }
    }

    std::vector<nexus_action_service_definition::TrajectoryGoal> getGoals(std::vector<Vec3> points, std::vector<double> gripper_points)
    {

        std::vector<nexus_action_service_definition::TrajectoryGoal> goals;

        int i = 0;

        for (auto p : points)
        {
            nexus_action_service_definition::floatArrays control_points;
            std::vector<double> max_acceleration = {max_acc, max_acc, max_acc};
            std::vector<double> max_vel_vec = {max_vel, max_vel, max_vel};

            nexus_action_service_definition::TrajectoryGoal goal = action_service_trajectory::getGoal(
                p[0],
                p[1],
                p[2],
                parabolic_offset,
                projection_time,
                control_points,
                max_acceleration,
                max_vel_vec,
                max_gripper_acceleration,
                SEQUENCE,
                PROFILE,
                open_gripper,
                time_open_gripper_offset_percentage,
                time_gripper_offset,
                use_blow,
                time_blow_offset ,
                blow_time,
                collision_avoidance,
                wait_time_thread_pad,
                check_working_area,
                resolution,
                twist_resolution,
                gripper_pad,
                gripper_points[i],
                twist_base,
                dry_run,
                exhaustive_debug,
                time_debug,
                publish_termination_time,
                trigger_gripper,
                go_up_height_x,
                go_up_height_y,
                go_up_height_z,
                go_up_resolution,
                final_duration);

            goals.push_back(goal);
            i++;
        }

        return goals;
    }

    void sendAndWait(nexus_action_service_definition::TrajectoryGoal goal)
    {
        ac->sendGoal(goal, boost::bind(&TrajectoryCaller::trajDoneCb, this, _1, _2));
        ac->waitForResult(ros::Duration(0));
        return;
    }
};
