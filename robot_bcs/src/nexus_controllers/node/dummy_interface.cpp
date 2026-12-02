#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <actionlib/server/simple_action_server.h>
#include <nexus_action_service_definition/TrajectoryAction.h>
#include <nexus_action_service_definition/GripperAction.h>
#include <nexus_action_service_definition/BlowAction.h>
#include <nexus_pause_control/PauseAction.h>
#include <tf/transform_broadcaster.h>
#include <thread>
#include <atomic>
#include <optional>

#include <chrono>

class DummyInterface
{
public:
    DummyInterface(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh),
                                                                m_action_server(nh, "trajectory_action", boost::bind(&DummyInterface::executeCB, this, _1), false), m_g_action_server(nh, "gripper_action", boost::bind(&DummyInterface::executeGCb, this, _1), false), m_b_action_server(nh, "blow_action", boost::bind(&DummyInterface::executeBCb, this, _1), false), m_p_action_server(nh, "pause_robot_interface", boost::bind(&DummyInterface::executePCb, this, _1), false)
    {

        m_pose.x = 0;
        m_pose.y = 0;
        m_pose.z = -0.58;
        m_pose_publisher = m_nh.advertise<geometry_msgs::Point>("delta_topic", 1);
        m_action_server.start();
        m_g_action_server.start();
        m_b_action_server.start();

        m_control_thread_boolean = true;
        m_control_thread = std::thread(&DummyInterface::controlThread, this);

        m_pnh.param<std::string>("delta_frame_name", m_delta_frame_name, "delta_frame");
        m_pnh.param<std::string>("delta_ee_name", m_delta_ee_name, "delta_ee");
    }
    ~DummyInterface();
    void controlThread();

private:
    void executeCB(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    void executeGCb(const nexus_action_service_definition::GripperGoalConstPtr &goal);
    void executeBCb(const nexus_action_service_definition::BlowGoalConstPtr &goal);
    void executePCb(const nexus_pause_control::PauseGoalConstPtr &goal);

    std::atomic_bool m_control_thread_boolean;
    std::thread m_control_thread;

    geometry_msgs::Point m_pose;
    ros::Publisher m_pose_publisher;

    ros::NodeHandle m_nh, m_pnh;
    actionlib::SimpleActionServer<nexus_action_service_definition::TrajectoryAction> m_action_server;

    nexus_action_service_definition::TrajectoryFeedback m_action_feedback;
    nexus_action_service_definition::TrajectoryResult m_action_result;

    actionlib::SimpleActionServer<nexus_action_service_definition::GripperAction> m_g_action_server;
    actionlib::SimpleActionServer<nexus_action_service_definition::BlowAction> m_b_action_server;
    actionlib::SimpleActionServer<nexus_pause_control::PauseAction> m_p_action_server;

    nexus_action_service_definition::GripperResult m_gaction_result;
    nexus_action_service_definition::BlowResult m_baction_result;
    nexus_pause_control::PauseResult m_paction_result;

    std::string m_delta_frame_name;
    std::string m_delta_ee_name;

    tf::TransformBroadcaster m_tf_br;
};

DummyInterface::~DummyInterface()
{
    m_control_thread_boolean = false;
    if (m_control_thread.joinable())
        m_control_thread.join();
}

void DummyInterface::executeCB(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal)
{

    std::cout << "[DummyInterface::executeCB] goal: " << goal->x << ' ' << goal->y << ' ' << goal->z << " total : " << goal->total_duration << " spline duration: " << goal->spline_duration << " go up height " << goal->go_up_height_z << std::endl;
    
    double start_x = m_pose.x;
    double start_y = m_pose.y;
    double start_z = m_pose.z;

    std::chrono::time_point<std::chrono::high_resolution_clock> go_up_start_time;
    bool done_spline = false;
    bool go_up = false;
    double go_up_time = goal->total_duration - goal->spline_duration;

    ros::Rate r(30);
    auto start_time = std::chrono::high_resolution_clock::now();
    
    double final_z = goal->z + goal->go_up_height_z;

    while (ros::ok())
    {
        
        auto current_time = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> total_elapsed_seconds = current_time - start_time;

        double t = total_elapsed_seconds.count() / goal->spline_duration;
        double t_up = (total_elapsed_seconds.count() - goal->spline_duration) / (goal->total_duration - goal->spline_duration);

        if (t < 1)
        {
            switch (goal->sequence)
            {
            case nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE:
            case nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE_GRIPPER:
                m_pose.x = start_x + t * (goal->x - start_x);
                m_pose.y = start_y + t * (goal->y - start_y);
                m_pose.z = start_z + t * (goal->z - start_z);
                done_spline = true;
                break;
            default:
                break;
            }
            start_z = m_pose.z;
        }
        else if (t == 1)
        {
            m_pose.x = goal->x;
            m_pose.y = goal->y;
            m_pose.z = goal->z;
            start_z = m_pose.z;
        }
        else if (goal->total_duration != goal->spline_duration)
        {
            m_pose.x = goal->x;
            m_pose.y = goal->y;
            m_pose.z = start_z + t_up * (goal->go_up_height_z);
        }

        // Break the loop after total_duration
        if (total_elapsed_seconds.count() >= goal->total_duration)
        {
            m_pose.z = final_z;
            break;
        }

        r.sleep();
        
    }
    
    m_action_server.setSucceeded(m_action_result);
    return;
}

void DummyInterface::executeGCb(const nexus_action_service_definition::GripperGoalConstPtr &goal)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(75));
    m_gaction_result.success = true;
    m_g_action_server.setSucceeded(m_gaction_result);
    return;
}

void DummyInterface::executeBCb(const nexus_action_service_definition::BlowGoalConstPtr &goal)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(75));
    m_baction_result.success = true;
    m_b_action_server.setSucceeded(m_baction_result);
    return;
}

void DummyInterface::executePCb(const nexus_pause_control::PauseGoalConstPtr &goal)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    m_p_action_server.setSucceeded(m_paction_result);
    return;
}

void DummyInterface::controlThread()
{
    ros::Rate rate(30);

    while (ros::ok())
    {
        if (!m_control_thread_boolean)
            return;

        m_pose_publisher.publish(m_pose);

        tf::Quaternion q;
        q.setRPY(0, 0, 0);
        m_tf_br.sendTransform(tf::StampedTransform(tf::Transform(q, tf::Vector3(m_pose.x, m_pose.y, m_pose.z)), ros::Time::now(),
                                                   m_delta_frame_name, m_delta_ee_name));

        rate.sleep();
    }
}

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "dummy_interface");
    ros::NodeHandle nh, pnh("~");

    DummyInterface di = DummyInterface(nh, pnh);
    ros::AsyncSpinner spinner(0);
    spinner.start();
    ros::waitForShutdown();
}
