#include "controller.h"

/* Calls the trajectory interface, to move the arm*/

void Controller::sendTrajectory(double x, \
                        double y, \
                        double z, \
                        const std::vector<double>& twist_base,\
                        const std::vector<double>& max_acceleration, \
                        const std::vector<double>& max_velocity, \
                        uint8_t sequence, \
                        uint8_t profile, \
                        const double& wait_time_thread_pad, \
                        const double& go_up_height_x, \
                        const double& go_up_height_y, \
                        const double& go_up_height_z, \
                        const int& go_up_resolution,
                        bool collision_avoidance, \
                        const std::vector<Vec3>& control_points,\
                        const double& gripper_target, \
                        bool check_working_area,\
                        bool publish_termination_time,\
                        bool trigger_gripper,
                        bool open_gripper,
                        bool use_blow,
                        bool final_duration,
                        const double& total_duration,
                        const double& spline_duration,
                        std::string target_class,
                        uint32_t target_id)
{

    if (m_trajectory_active)
    {
        ROS_ERROR("Trajectory should never be active here!");
        return;
    }

    // TODO avoid copy
    nexus_action_service_definition::floatArrays arr_vec;
    for (const auto &cp : control_points)
    {
        nexus_action_service_definition::floatArray arr;
        arr.array.push_back(cp[0]);
        arr.array.push_back(cp[1]);
        arr.array.push_back(cp[2]);
        arr_vec.arrays.push_back(arr);
    }

    nexus_action_service_definition::TrajectoryGoal goal = action_service_trajectory::getGoal(
        x,
        y,
        z,
        go_up_height_z,
        m_projection_time,
        arr_vec,
        max_acceleration,
        max_velocity,
        m_max_gripper_acceleration,
        sequence,
        profile,
        open_gripper,
        m_time_open_gripper_offset,
        m_time_gripper_offset,
        m_use_blow,
        m_time_blow_offset,
        m_blow_time,
        collision_avoidance ,
        wait_time_thread_pad ,
        check_working_area,
        m_resolution,
        m_twist_resolution,
        m_gripper_pad,
        gripper_target,
        twist_base,
        m_dry_run,
        m_exhaustive_debug,
        m_time_debug,
        publish_termination_time,
        trigger_gripper,
        go_up_height_x,
        go_up_height_y,
        go_up_height_z,
        go_up_resolution,
        final_duration,
        total_duration,
        spline_duration,
        target_class,
        target_id
    );

    if (m_user_input)
    {

        ROS_WARN("please enter input");
        char input;
        std::cin >> input;
        if (!(input == 'g'))
        {
            return;
        }
    }

    if (!m_really_send)
    {
        return;
    }

    /* Action clinet triggeerd, with registerd callbacks */
    m_trajectory_client->sendGoal(goal,
                                  boost::bind(&Controller::trajDoneCb, this, _1, _2),
                                  boost::bind(&Controller::activeCb, this));
}

/* Trajcetory is not actuive as of this callback*/
void Controller::trajDoneCb(const actionlib::SimpleClientGoalState &state, const nexus_action_service_definition::TrajectoryResultConstPtr &result)
{
    m_abort_condition = result->abort_condition;
    m_goal_state = std::make_unique<actionlib::SimpleClientGoalState>(state);
    m_goal_result = std::make_unique<nexus_action_service_definition::TrajectoryResult>(*result);

    m_trajectory_active = false;
}

/* Trajectory is active as of this callabac*/
void Controller::activeCb()
{
    m_trajectory_active = true;
}

bool Controller::goToRestPosition(bool check_working_area, bool check_collision)
{

    geometry_msgs::Point delta_pose;
    {
        std::lock_guard<std::mutex> scoped_lock(m_delta_pose_lock);
        delta_pose = *m_delta_pose;
    }

    if ((Vec3(delta_pose.x, delta_pose.y, delta_pose.z) - m_rest_position).norm() < 0.02)
    {
        return true;
    }

    double total_duration;
    if (m_sim_mode)
    {
        uint8_t abort_condition;
        double expected_duration;
        
        m_time_projector->getPredictedTime(delta_pose,
                                             m_rest_position[0], m_rest_position[1], m_rest_position[2],
                                             nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT,
                                             m_max_velocity,
                                             m_max_acceleration,
                                             Eigen::VectorXd(), Eigen::VectorXd(),
                                             expected_duration,
                                             total_duration,
                                             abort_condition, 
                                             true);
                
    }

    double gripper_target;
    std::vector<double> twist;
    std::vector<Vec3> control_points;

    return moveCommand(m_rest_position[0],
                    m_rest_position[1],
                    m_rest_position[2],
                    nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT,
                    m_wait_time_thread_pad,
                    m_max_acceleration,
                    control_points,
                    twist,
                    0,
                    0,
                    0,
                    check_collision,
                    check_working_area,
                    gripper_target,
                    false,
                    false,
                    false,
                    false,
                    false,
                    false,
                    total_duration,
                    total_duration
                    );
                    
}

bool Controller::moveCommand(const double &x,
                             const double &y,
                             const double &z,
                             uint8_t profile_type,
                             const double &wait_time_thread_pad,
                             const std::vector<double> &max_acceleration,
                             const std::vector<Vec3> &control_points,
                             std::vector<double> &twist,
                             const double &go_up_height_x,
                             const double &go_up_height_y,
                             const double &go_up_height_z,
                             bool collision_avoidance,
                             bool check_working_area,
                             double gripper_target,
                             bool gripper_rotate,
                             bool publish_termination_time,
                             bool trigger_gripper,
                             bool open_gripper,
                             bool use_blow,
                             bool final_duration,
                             const double & total_duration,
                             const double & spline_duration,
                             std::string target_class,
                             uint32_t target_id
                             )
{

    if (!(m_codian_manager.isInWorkingArea(x, y, z, 0.0)))
    {
        ROS_ERROR("[Controller::MoveCommand]: %s point %f %f %f sent to pull move command not in workspace!", m_delta_frame_name.c_str(), x, y, z);
        m_abort_condition = _abort_conditions_.WORKSPACE_VIOLATION;
        return false;
    }

    if ((profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST || profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP || profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST))
    {
        if (!twist.size())
            throw std::runtime_error("[Controller::moveCommand] Twist should not be empty");
    }

    uint8_t sequence;
    if (gripper_rotate)
    {
        sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE_GRIPPER;
    }
    else
    {
        sequence = nexus_action_service_definition::TrajectoryGoal::TYPE_MOVE;
    }

    sendTrajectory(x, \
                   y, \
                   z, \
                twist,\
                max_acceleration, \
                m_max_velocity, \
                sequence, \ 
                profile_type, \
                wait_time_thread_pad, \
                go_up_height_x, \
                go_up_height_y, \
                go_up_height_z, \
                m_go_up_resolution, \
                collision_avoidance, \
                control_points, \
                gripper_target, \
                check_working_area, \
                publish_termination_time, \
                trigger_gripper, \
                open_gripper, \
                use_blow, \
                final_duration, \
                total_duration, \
                spline_duration,
                target_class,
                target_id);

    m_trajectory_client->waitForResult();

    if ((*m_goal_state) == actionlib::SimpleClientGoalState::ABORTED)
    {
        if ((m_abort_condition == _abort_conditions_.AXIS_NOT_ENABLED))
        {
            ROS_ERROR("%s: [Controller::moveCommand]: Trajectory Aborted!: %s. One of the Axis of the delta is not enabled.", m_delta_frame_name.c_str(), _abort_conditions_.to_string(m_abort_condition).c_str());
        }
        else 
        if ((m_abort_condition == _abort_conditions_.TIMEOUT_ON_TARGET_REACHED))
        {
            ROS_FATAL("%s: [Controller::moveCommand]: Trajectory Aborted!: %s. At least one of the delta axis motion did not finish in time. Inspect the operation immediately!", m_delta_frame_name.c_str(), _abort_conditions_.to_string(m_abort_condition).c_str());    
        }
        else 
        if ((m_abort_condition == _abort_conditions_.OPTIMAL_OPTIMIZATION_FAILED))
        {
            ROS_WARN("%s: [Controller::moveCommand]: Trajectory Aborted!: %s. Optimization routine failed, ensure this delta is still moving well. Report otherwise", m_delta_frame_name.c_str(), _abort_conditions_.to_string(m_abort_condition).c_str()); 
        }
        else 
        if ((m_abort_condition == _abort_conditions_.KINEMATIC_ERROR))
        {
            ROS_ERROR("%s: [Controller::moveCommand]: Trajectory Aborted!: %s. Kinematic error %f %f %f! Report to Engineering.", m_delta_frame_name.c_str(), _abort_conditions_.to_string(m_abort_condition).c_str(), x, y, z);    
        }
        else
        if ((m_abort_condition == _abort_conditions_.WORKSPACE_VIOLATION))
        {
            ROS_ERROR("%s: [Controller::moveCommand]: Trajectory Aborted!: %s. Workspace Violation %f %f %f! Report to Engineering.", m_delta_frame_name.c_str(), _abort_conditions_.to_string(m_abort_condition).c_str(), x, y, z);       
            ROS_ERROR("%s: [Controller::moveCommand]: Associated control points", m_delta_frame_name.c_str());

            for (const auto& i : control_points)
            {
                ROS_ERROR("%s: [Controller::moveCommand]: %f %f %f", m_delta_frame_name.c_str(), i[0], i[1], i[2]);
            }   
        }
        else
        if ((m_abort_condition == _abort_conditions_.INVALID_SEQUENCE_TYPE) ||
            (m_abort_condition == _abort_conditions_.INVALID_PROFILE_TYPE) ||
            (m_abort_condition == _abort_conditions_.MAX_VELOCITY_VECTOR_INVALID) ||
            (m_abort_condition == _abort_conditions_.MAX_ACCELERATION_VECTOR_INVALID) ||
            (m_abort_condition == _abort_conditions_.MAX_VELOCITY_VALUE_INVALID) ||
            (m_abort_condition == _abort_conditions_.MAX_ACCELERATION_VALUE_INVALID) ||
            (m_abort_condition == _abort_conditions_.RESOLUTION_INVALID) ||
            (m_abort_condition == _abort_conditions_.TWIST_VECTOR_INVALID) ||
            (m_abort_condition == _abort_conditions_.TRAJECTORY_SIZE_INVALID) ||
            (m_abort_condition == _abort_conditions_.GRIPPER_PAD_INVALID) ||
            (m_abort_condition == _abort_conditions_.CONTROL_POINTS_INVALID) ||
            (m_abort_condition == _abort_conditions_.PARABOLIC_OFFSET_INVALID) ||
            (m_abort_condition == _abort_conditions_.PREPARE_FOR_PVT_FAILED_UPPER_BOUNDARY) ||
            (m_abort_condition == _abort_conditions_.INVALID_PROCESSING_SEQUENCE) ||
            (m_abort_condition == _abort_conditions_.PROJECTION_TIME_INVALID) ||
            (m_abort_condition == _abort_conditions_.GO_UP_HEIGHT_INVALID)
                 )
        {
            ROS_FATAL("%s: [Controller::moveCommand]: Trajectory Aborted!: %s", m_delta_frame_name.c_str(), _abort_conditions_.to_string(m_abort_condition).c_str());
            throw std::runtime_error("Logic Error indicated by abort condition");
        }

        return false;
    }
    else
    {
        return true;
    }
}

void Controller::gripCommand(bool close) const
{
    nexus_action_service_definition::GripperGoal goal;
    goal.close = close;
    m_gripper_client->sendGoal(goal);
    m_gripper_client->waitForResult();
}

void Controller::blowCommand(bool blow, bool wait) const
{
    nexus_action_service_definition::BlowGoal goal;
    goal.blow = blow;
    goal.time = m_blow_time;
    goal.stop_eventual = true;
    m_blow_client->sendGoal(goal);
    if (wait)
    {
        m_blow_client->waitForResult();
    }
}
