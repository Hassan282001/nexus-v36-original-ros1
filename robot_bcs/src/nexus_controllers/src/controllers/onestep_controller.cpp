#include "onestep_controller.h"

OneStepController::OneStepController(ros::NodeHandle &nh, ros::NodeHandle &pnh) : m_nh(nh), m_pnh(pnh), Controller(nh, pnh, CONTROLLER_TYPES::C_ONESTEP)
{

    if (m_shutdown)
    {
        return;
    }

    if (m_use_gripper)
    {
        gripCommand(false);
    }

    pause_robot(false, true);

    m_state = STATES::ST_GO_TO_REST;
    m_last_state = STATES::ST_GO_TO_REST;

    m_sources_found = false;
    m_control_thread_boolean = true;
    m_control_thread = std::thread(&OneStepController::controlThread, this);

    ROS_INFO("[OneStepController]: Initialized");
}

OneStepController::~OneStepController()
{
    m_control_thread_boolean = false;
    if (m_control_thread.joinable())
        m_control_thread.join();
}

void OneStepController::waitForSources()
{

    while (!(m_delta_pose.has_value()))
    {
        ROS_WARN_THROTTLE(0.5, "[OneStepController::controlThread]: Have not received delta pose");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    if (m_project_time)
    {
        while (!m_odom.has_value())
        {
            ROS_WARN_THROTTLE(0.5, "[OneStepController::controlThread]: Have not received odom value");
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
    }

    ROS_INFO("[OneStepController::waitForSources]: %s: sources found!", m_delta_frame_name.c_str());
    m_sources_found = true;
}

void OneStepController::controlThread()
{
    while (true)
    {
        if (!m_control_thread_boolean)
        {
            return;
        }

        /* If trajectory is active, continue looping*/
        if (m_trajectory_active)
        {
            ROS_WARN("Trajectory is active in loop");
            continue;
        }

        if (m_visualize_target)
            deleteVisualization();

        if (!m_sources_found)
            continue;

        if (m_state == STATES::ST_IDLE)
        {

            if (m_debug)
                ROS_INFO_THROTTLE(1, "%s: ST_IDLE : Weeding Paused %d", m_delta_frame_name.c_str(), m_weeding_paused);
            
            if (m_weeding_paused)
            {
                m_state = STATES::ST_IDLE;
                m_last_state = STATES::ST_IDLE;
            }
            else
            {
                std::lock_guard<std::mutex> lock(m_prune_mutex);
                state_idle();
            }

            continue;
        }
        else if (m_state == STATES::ST_GO_TO_REST)
        {
            if (m_debug)
                ROS_INFO("%s: ST_GO_TO_REST", m_delta_frame_name.c_str());
            publishState();

            ROS_DEBUG_THROTTLE(0.5, "%s: [OneStepController] STATES::ST_GO_TO_REST", m_delta_frame_name.c_str());

            state_goToRest();

            continue;
        }
        else if (m_state == STATES::ST_PROJECT_PULL)
        {
            if (m_debug)
                ROS_INFO("%s: ST_PROJECT_PULL", m_delta_frame_name.c_str());
            publishState();

            geometry_msgs::Point delta_pose;
            {
                std::lock_guard<std::mutex> scoped_lock(m_delta_pose_lock);
                delta_pose = *m_delta_pose;
            }

            if (!(m_codian_manager.isInWorkingArea(delta_pose.x, delta_pose.y, delta_pose.z, 0.0)))
            {
                ROS_ERROR("[OneStepController::ST_PROJECT_PULL]: Starting outside working area!");
                m_state = STATES::ST_GO_TO_REST;
                m_last_state = STATES::ST_PROJECT_PULL;
                continue;
            }

            if (m_weeding_paused)
            {
                ROS_DEBUG("[OneStepController] %s: Switching from STATES::ST_PROJECT_PULL to STATES::ST_GO_TO_REST", m_delta_frame_name.c_str());
                m_state = STATES::ST_GO_TO_REST;
                m_last_state = STATES::ST_PROJECT_PULL;
                continue;
            }

            std::lock_guard<std::mutex> lock(m_prune_mutex);
            state_projectPull();

            continue;
        }
        else if (m_state == STATES::ST_ERROR)
        {
            publishState();
            state_error();
            continue;
        }
        else
        {
            std::string ss = "Invalid state " + std::to_string(m_state) + " in One Step Controller!";
            throw std::runtime_error(ss);
        }
    }
}
