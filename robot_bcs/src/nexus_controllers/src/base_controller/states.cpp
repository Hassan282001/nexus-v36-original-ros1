#include "controller.h"

void Controller::state_goToRest()
{

    if (!goToRestPosition(true, true))
    {
        
        if (m_abort_condition == _abort_conditions_.COLLISION_VIOLATION_D2D)
        {

            ROS_ERROR("%s: [state_goToRest]: COLLISION_VIOLATION_D2D (delta to delta) in go to rest", m_delta_frame_name.c_str());
            bool success = goToRestPosition(true, false);

            if (!success)
            {
                ROS_ERROR("%s: [state_goToRest]: Failed in go to rest state despite ignoring collision", m_delta_frame_name.c_str());
                m_state = STATES::ST_ERROR;
                m_last_state = STATES::ST_GO_TO_REST;
                return;
            }
        }
        else if (m_abort_condition == _abort_conditions_.COLLISION_VIOLATION_WALL)
        {

            ROS_ERROR("%s: [state_goToRest]: COLLISION_VIOLATION_WALL (delta to wall) in go to rest state", m_delta_frame_name.c_str());
            bool success = goToRestPosition(true, false);

            if (!success)
            {
                ROS_ERROR("%s: [state_goToRest]: Failed in go to rest state despite ignoring collision", m_delta_frame_name.c_str());
                m_state = STATES::ST_ERROR;
                m_last_state = STATES::ST_GO_TO_REST;
                return;
            }
            return;
        }
        else if (m_abort_condition == _abort_conditions_.WORKSPACE_VIOLATION ||
                 m_abort_condition == _abort_conditions_.WALL_VIOLATION)
        {
            if (m_abort_condition == _abort_conditions_.WORKSPACE_VIOLATION) ROS_ERROR("%s: [state_goToRest]: Workspace Violation in go to rest state", m_delta_frame_name.c_str());
            else if (m_abort_condition == _abort_conditions_.WALL_VIOLATION) ROS_ERROR("%s: [state_goToRest]: Wall Violation in go to rest state", m_delta_frame_name.c_str());
            
            bool success = goToRestPosition(false, true);

            if (!success)
            {
                ROS_ERROR("%s: [state_goToRest]: Failed in go to rest state despite ignoring working area and wall checks", m_delta_frame_name.c_str());
                m_state = STATES::ST_ERROR;
                m_last_state = STATES::ST_GO_TO_REST;
                return;
            }
        }
        else if (
            m_abort_condition == _abort_conditions_.OPTIMAL_OPTIMIZATION_FAILED)
        {
            ROS_ERROR("%s: [state_goToRest]: OPTIMAL_OPTIMIZATION_FAILED in go to rest state", m_delta_frame_name.c_str());
            m_state = STATES::ST_ERROR;
            m_last_state = STATES::ST_GO_TO_REST;
            return;
        }
        else if (m_abort_condition == _abort_conditions_.PREPARE_FOR_PVT_FAILED_EMPTY)
        {
            ROS_WARN("%s: [state_goToRest]: Prepare for PVT Failure.");
        }
    }
    
    if (m_use_gripper)
    {
        gripCommand(false);
    }

    pause_robot(false);
    m_error_counter = 0;

    m_state = STATES::ST_IDLE;
    m_last_state = STATES::ST_GO_TO_REST;
    return;
}

void Controller::abandonProjectPull(const uint32_t measurement_id, PreviousPointChecker& abandoned_previous_point_checker, ros::Publisher& publisher)
{
    
    abandoned_previous_point_checker.addVisitedPoint(measurement_id);
    
    if (m_publish_statistics)
    {
        std_msgs::UInt32 msg;
        msg.data = measurement_id;
        publisher.publish(msg);
    }

    return;
}


void Controller::attemptProjectPull(const uint32_t measurement_id, PreviousPointChecker& attempted_previous_point_checker, ros::Publisher& commanded_publisher)
{
    attempted_previous_point_checker.addVisitedPoint(measurement_id);
    
    if (m_publish_statistics)
    {
        std_msgs::UInt32 msg;
        msg.data = measurement_id;
        commanded_publisher.publish(msg);
    }
    return;
}

bool Controller::stageOneProject(const ros::Time& reference_stamp, 
                                 const Eigen::VectorXd &lin_vel,
                                 const Eigen::VectorXd &ang_vel,
                                 double& x, double& y, double& z, const uint32_t measurement_id, PreviousPointChecker& abandoned_previous_point_checker, ros::Publisher& abandoned_publisher)
{

    
    if (!(m_time_projector->m_bag_test_mode))
    {
        double now = ros::Time::now().toSec();
        double dt = (now - reference_stamp.toSec());
        dt += m_time_projector->m_padding_time;
        transformAndProject(x, y, z, lin_vel, ang_vel, m_delta_frame_name, "base_footprint", dt, m_listener);

        if (!m_codian_manager.isInWorkingArea(x, y, z, 0.0))
        {
            abandonProjectPull(measurement_id, abandoned_previous_point_checker, abandoned_publisher);
            ROS_WARN("Controller::predictAndProject: %s Outside working area after first transformation", m_delta_frame_name.c_str());
            return false;
        }
    }

    return true;
}

bool Controller::stageTwoProject(
                                 const double& t_spline,
                                 const Eigen::VectorXd &lin_vel,
                                 const Eigen::VectorXd &ang_vel,
                                 double& x, double& y, double& z, const uint32_t measurement_id, PreviousPointChecker& abandoned_previous_point_checker, ros::Publisher& abandoned_publisher)
{
    transformAndProject(x, y, z, lin_vel, ang_vel, m_delta_frame_name, "base_footprint", t_spline, m_listener);

    if (!m_codian_manager.isInWorkingArea(x, y, z, 0.0))
    {
        abandonProjectPull(measurement_id, abandoned_previous_point_checker, abandoned_publisher);
        ROS_WARN("Controller::predictAndProject: %s Outside working area after second transformation", m_delta_frame_name.c_str());
        return false;
    }

    return true;
}

bool Controller::predict(double &x, double &y, double &z, 
                            const Eigen::VectorXd &lin_vel,
                            const Eigen::VectorXd &ang_vel,
                            double &t_spline,
                            double& total_duration,
                            const uint32_t measurement_id,
			                PreviousPointChecker& abandoned_previous_point_checker,
                            ros::Publisher& abandoned_publisher,
                            bool full_trajectory
                        )
{
    geometry_msgs::Point delta_pose;
    {
        std::lock_guard<std::mutex> scoped_lock(m_delta_pose_lock);
        delta_pose = *m_delta_pose;
    }

    uint8_t abort_condition;
    bool ret = m_time_projector->getPredictedTime(delta_pose,
                                             x, y, z,
                                             m_profile_type,
                                             m_max_velocity,
                                             m_max_acceleration,
                                             lin_vel, ang_vel,
                                             t_spline,
                                             total_duration,
                                             abort_condition,
                                             full_trajectory);

    if (!ret)
    {
	    ROS_ERROR("%s: Failed to get predicted time for %f %f %f, with abort condition %s", m_delta_frame_name.c_str(), x, y, z, _abort_conditions_.to_string(abort_condition).c_str());
	    abandonProjectPull(measurement_id, abandoned_previous_point_checker, abandoned_publisher);
        return false;
    }

    return true;
}

Controller::GRID_SAMPLER_RETURN_CONDITION Controller::gridSamplerPrediction(double& x, double& y, double& z,
                                       double &t_spline,
                                       const Eigen::VectorXd &lin_vel)
{

    geometry_msgs::Point delta_pose;
    {
        std::lock_guard<std::mutex> scoped_lock(m_delta_pose_lock);
        delta_pose = *m_delta_pose;
    }

    geometry_msgs::PointStamped point_out;
    transformStaticPoint(x, y, z, m_delta_frame_name, "base_footprint", point_out);
    double original_target_y_base = point_out.point.y;

    std::pair<double, double> back_of_working_area;
    bool ret = m_codian_manager.getIntersectionOfBackOfWA(original_target_y_base, back_of_working_area);
    
    if (!ret)
    {
        ROS_FATAL("%s: Failed to get intersection points for %f %f %f", m_delta_frame_name.c_str(), x, y, z);
        return GRID_SAMPLER_RETURN_CONDITION::LOGIC;
    }

    double min_error_x, min_error_y, min_error_z, min_error;

    Eigen::VectorXd lin_vel_x_only(3);
    lin_vel_x_only << lin_vel(0), 0, 0;
    Eigen::VectorXd ang_vel_zero(3);
    ang_vel_zero << 0, 0, 0;
    
    try
    {  

        double back_x;
        double back_y;
        double back_z;

        double scale_factor = sqrt(pow(back_of_working_area.first - x, 2) + pow(back_of_working_area.second - y, 2) + 0.0004);

        back_x = x + m_delta_zero_twist_vector.getX() * scale_factor;               
        back_y = y + m_delta_zero_twist_vector.getY() * scale_factor;    
        back_z = z + m_delta_zero_twist_vector.getZ() * scale_factor;    

        m_grid_search->findMinError(x, y, z,
                    back_x, back_y, back_z, 
                    delta_pose,
                    lin_vel_x_only, ang_vel_zero,
                    min_error_x, min_error_y, min_error_z, min_error, 
                    t_spline);
    }
    catch(...)
    {
        ROS_ERROR("%s: Exception to get min error for xyz: %f %f %f, delta_pose %f %f %f, back of wa coords %f %f, lin_vel %f", 
                                m_delta_frame_name.c_str(), 
                                x, y, z, 
                                delta_pose.x, delta_pose.y, delta_pose.z,
                                back_of_working_area.first, back_of_working_area.second,
                                lin_vel(0));
        return GRID_SAMPLER_RETURN_CONDITION::EXCEPTION;
    }

    if (min_error > 0.005)
    {
        //ROS_ERROR("%s: Failed to get min error for %f %f %f, with error at %f", m_delta_frame_name.c_str(), x, y, z, min_error);
        return GRID_SAMPLER_RETURN_CONDITION::WORKING_AREA;
    }
    
    x = min_error_x;
    y = min_error_y;
    z = min_error_z;
    return GRID_SAMPLER_RETURN_CONDITION::NONE;
}

bool Controller::legacyPrediction(const uint32_t measurement_id,
			     	               PreviousPointChecker& abandoned_previous_point_checker,
                                   ros::Publisher& abandoned_publisher,
                                   double &t_spline,
                                   double& total_duration,
                                   double &x, double &y, double &z,
                                   const Eigen::VectorXd &lin_vel,
                                   const Eigen::VectorXd &ang_vel)
{
    bool predictRes = predict(
                        x, y, z, 
                        lin_vel,
                        ang_vel,
                        t_spline,
                        total_duration,
                        measurement_id, abandoned_previous_point_checker, abandoned_publisher,
                        false
                        );

    if (!predictRes) return false;

    bool stageTwoRes = stageTwoProject(t_spline,
                                    lin_vel,
                                    ang_vel,
                                    x, y, z, measurement_id, abandoned_previous_point_checker, abandoned_publisher);
        
    if (!stageTwoRes) return false;

    return true;
}

bool Controller::predictAndProject(const uint32_t measurement_id,
			     	               PreviousPointChecker& abandoned_previous_point_checker,
                                   ros::Publisher& abandoned_publisher,
                                   double &t_spline,
                                   double& total_duration,
                                   const double &orig_x, const double &orig_y, const double &orig_z,
                                   double &x, double &y, double &z,
                                   const Eigen::VectorXd &lin_vel,
                                   const Eigen::VectorXd &ang_vel,
                                   const ros::Time &reference_stamp)
{

    x = orig_x;
    y = orig_y;
    z = orig_z;

    bool stageOneRes = stageOneProject(reference_stamp, 
                    lin_vel,
                    ang_vel,
                    x, y, z, measurement_id, abandoned_previous_point_checker, abandoned_publisher);

    if (!stageOneRes) return false;
    
    if (m_duration_from_file)
    {
        GRID_SAMPLER_RETURN_CONDITION grid_sampler_result = gridSamplerPrediction(x, y, z, t_spline, lin_vel);

        if (grid_sampler_result == GRID_SAMPLER_RETURN_CONDITION::EXCEPTION || 
            grid_sampler_result == GRID_SAMPLER_RETURN_CONDITION::LOGIC)
        {
            bool legacy_ret = legacyPrediction(measurement_id,
			     	               abandoned_previous_point_checker,
                                   abandoned_publisher,
                                   t_spline,
                                   total_duration,
                                   x, y, z,
                                   lin_vel,
                                   ang_vel);

            if (!legacy_ret) return legacy_ret;
        }
        else if (grid_sampler_result == GRID_SAMPLER_RETURN_CONDITION::WORKING_AREA)
        {
            abandonProjectPull(measurement_id, abandoned_previous_point_checker, abandoned_publisher);
            ROS_WARN("Controller::predictAndProject: %s Outside working area after grid sampler transformation", m_delta_frame_name.c_str());
            return false;    
        }

    }
    else
    {
        bool legacy_ret = legacyPrediction(measurement_id,
			     	               abandoned_previous_point_checker,
                                   abandoned_publisher,
                                   t_spline,
                                   total_duration,
                                   x, y, z,
                                   lin_vel,
                                   ang_vel);

        if (!legacy_ret) return legacy_ret;

    }
    
    if (m_sim_mode || m_predict_trajectory_times)
    {
        bool predictRes = predict(x, y, z, 
                        lin_vel,
                        ang_vel,
                        t_spline,
                        total_duration,
                        measurement_id, abandoned_previous_point_checker, abandoned_publisher,
                        true);

        if (!predictRes) return false;
        
    }

    return true;
}

void Controller::state_projectPull()
{

    double x, y, z;
    double t_spline;
    double total_duration;
    double gripper_target = 0;

    uint32_t target_id;
    
    Eigen::VectorXd lin_vel(3);
    Eigen::VectorXd ang_vel(3);

    std::vector<int> working_area_weed_measurement_index;
    std::vector<int> working_area_crop_measurement_index;

    std::pair<int, bool> select_id_info;

    {

        std::lock_guard<std::mutex> scoped_lock(m_overhead_measurement_lock);
        getProjectionVelocity(lin_vel, ang_vel, m_overhead_current_stamp);
        
        /* Check for state switch*/
        updatePoints(m_overhead_weed_measurements, 
                        working_area_weed_measurement_index,
                        m_weed_attempted_previous_point_checker,
                        m_weed_abandoned_previous_point_checker,
                        m_weed_collision_point_checker
                    );

        bool nz_weed = working_area_weed_measurement_index.size() > 0;

        bool nz_crop = false;
        if (m_thinning){
            updatePoints(m_overhead_crop_measurements, 
                         working_area_crop_measurement_index,
                         m_crop_attempted_previous_point_checker,
                         m_crop_abandoned_previous_point_checker,
                         m_crop_collision_point_checker
                        );
            nz_crop = working_area_crop_measurement_index.size() > 0;
        }

        if (!nz_weed && !nz_crop)
        {
            if (m_pick_on_loop)
            {
                m_weed_attempted_previous_point_checker.clearPostedLandmarks();
                m_weed_collision_point_checker.clearPostedLandmarks();
                m_weed_abandoned_previous_point_checker.clearPostedLandmarks();

                if (m_thinning)
                {
                    m_crop_attempted_previous_point_checker.clearPostedLandmarks();
                    m_crop_collision_point_checker.clearPostedLandmarks();
                    m_crop_abandoned_previous_point_checker.clearPostedLandmarks();
                }
            }

            m_state = STATES::ST_GO_TO_REST;
            m_last_state = STATES::ST_PROJECT_PULL;
            
            return;
        }
    
        if (m_sample_random)
        {
            throw std::logic_error("random sampling not implemented");
        }
        else
        {
            geometry_msgs::Point delta_pose;
            {
                std::lock_guard<std::mutex> scoped_lock(m_delta_pose_lock);
                delta_pose = *m_delta_pose;
            }
            if (m_thinning) {
                select_id_info = m_target_prioritization.compute(m_overhead_weed_measurements, m_overhead_crop_measurements, delta_pose);
            }
            else {
                select_id_info = m_target_prioritization.compute(m_overhead_weed_measurements, delta_pose);
            }
        }
        
        if (m_project_time)
        {
            bool ret;
            if (!select_id_info.second)
            {
                ret = predictAndProject(m_overhead_weed_measurements.boxes[select_id_info.first].id,
                                        m_weed_abandoned_previous_point_checker,
                                        m_abandoned_weed_publisher,
                                        t_spline,
                                        total_duration,
                                        m_overhead_weed_measurements.boxes[select_id_info.first].delta[0], m_overhead_weed_measurements.boxes[select_id_info.first].delta[1], m_overhead_weed_measurements.boxes[select_id_info.first].delta[2],
                                        x, y, z,
                                        lin_vel,
                                        ang_vel,
                                        m_overhead_current_stamp
                                        );
            }
            else
            {
                ret = predictAndProject(m_overhead_crop_measurements.boxes[select_id_info.first].id,
                                        m_crop_abandoned_previous_point_checker,
                                        m_abandoned_crop_publisher,
                                        t_spline,
                                        total_duration,
                                        m_overhead_crop_measurements.boxes[select_id_info.first].delta[0], m_overhead_crop_measurements.boxes[select_id_info.first].delta[1], m_overhead_crop_measurements.boxes[select_id_info.first].delta[2],
                                        x, y, z,
                                        lin_vel,
                                        ang_vel,
                                        m_overhead_current_stamp
                                        );
            }
            
            if (!ret)
            {
                m_state = STATES::ST_PROJECT_PULL;
                m_last_state = STATES::ST_PROJECT_PULL;
                return;
            }
        }
        else
        {
            if (!select_id_info.second)
            {
                x = m_overhead_weed_measurements.boxes[select_id_info.first].delta[0];
                y = m_overhead_weed_measurements.boxes[select_id_info.first].delta[1];
                z = m_overhead_weed_measurements.boxes[select_id_info.first].delta[2];
            }
            else
            {
                x = m_overhead_crop_measurements.boxes[select_id_info.first].delta[0];
                y = m_overhead_crop_measurements.boxes[select_id_info.first].delta[1];
                z = m_overhead_crop_measurements.boxes[select_id_info.first].delta[2];
                
            }
        }

        if (!select_id_info.second)
        {
            attemptProjectPull(m_overhead_weed_measurements.boxes[select_id_info.first].id, m_weed_attempted_previous_point_checker, m_commanded_weed_publisher);
        }
        else
        {
            attemptProjectPull(m_overhead_crop_measurements.boxes[select_id_info.first].id, m_crop_attempted_previous_point_checker, m_commanded_weed_publisher);
        }
        
        if (!select_id_info.second)
        {
            target_id = m_overhead_weed_measurements.boxes[select_id_info.first].id;
        }
        else
        {
            target_id = m_overhead_crop_measurements.boxes[select_id_info.first].id;
        }
     
    }

    if (m_sim_mode)
    {

        bool predictRes;
        if (!select_id_info.second)
        {
            predictRes = predict(x, y, z, 
                                    lin_vel,
                                    ang_vel,
                                    t_spline,
                                    total_duration,
                                    target_id, 
                                    m_weed_abandoned_previous_point_checker,
                                    m_abandoned_weed_publisher,
                                    true);
        }
        else
        {
            predictRes = predict(x, y, z, 
                                    lin_vel,
                                    ang_vel,
                                    t_spline,
                                    total_duration,
                                    target_id, 
                                    m_crop_abandoned_previous_point_checker,
                                    m_abandoned_crop_publisher,
                                    true);
        }

        if (!predictRes) 
        {
            m_state = STATES::ST_PROJECT_PULL;
            m_last_state = STATES::ST_PROJECT_PULL;
            return;
        }
        
    }
    
    if (m_visualize_target)
    {
        std_msgs::ColorRGBA color;
        color.a = 1.0;
        color.r = 1.0;
        color.g = 0.0;
        color.b = 0.0;
        sendVisualization(tf::Vector3(x, y, z), color, 0);
    }
    std::vector<Vec3> control_points;

    geometry_msgs::Point delta_pose;
    {
        std::lock_guard<std::mutex> scoped_lock(m_delta_pose_lock);
        delta_pose = *m_delta_pose;
    }

    std::vector<double> twist;
    if (!m_ignore_twist_state)
    {
        twist = getBaseTwist();
    }

    double go_up_height_z;
    go_up_height_z = m_rest_position[2] - z;

    double z_up = z + go_up_height_z;
    if (z_up > (-padded_Z_tw))
    {
        ROS_WARN("go up height exceeds padding for command with z coordinate %f", z);
        z_up = -padded_Z_tw;
        go_up_height_z = z_up - z;
    }

    if (go_up_height_z <= 0)
    {
        ROS_FATAL("%s calculated go up height invalid!", m_delta_frame_name.c_str());
        go_up_height_z = 0;
    }

    double go_up_height_x = 0;
    double go_up_height_y = 0;
    
    if (m_profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST ||
        m_profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP ||
        m_profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP ||
        m_profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE
        )
    {
        nexus_trajectory::getRegularSpline(control_points, Vec3(delta_pose.x, delta_pose.y, delta_pose.z), Vec3(x, y, z));
    }
    else 
    if (
        m_profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST ||
        m_profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC
    )
    {
        nexus_trajectory::getRegularParabolic(control_points, Vec3(delta_pose.x, delta_pose.y, delta_pose.z), Vec3(x, y, z), go_up_height_z);
    }

    std::string target_class = (select_id_info.second) ? "crop" : "weed";

    if (moveCommand(x,
                    y,
                    z,
                    m_profile_type,
                    m_wait_time_thread_pad,
                    m_max_acceleration,
                    control_points,
                    twist,
                    go_up_height_x,
                    go_up_height_y,
                    go_up_height_z,
                    true,
                    true,
                    gripper_target,
                    m_gripper_optimize_rotation && m_gripper_optimization,
                    m_publish_termination_time,
                    m_use_gripper,
                    m_use_gripper,
                    m_use_blow,
                    (
                    (m_profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP) ||
                    (m_profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP)
                    ),
                    total_duration,
                    t_spline,
                    target_class,
                    target_id
                    )
    )                
    {

        
        m_weed_collision_point_checker.clearPostedLandmarks();
        m_crop_collision_point_checker.clearPostedLandmarks();
        
        if (m_publish_statistics && !select_id_info.second)
        {
            std_msgs::UInt32 msg;
            msg.data = target_id;
            if (!select_id_info.second)
            {
                m_attempted_weed_publisher.publish(msg);
            }
            else
            {
                m_attempted_crop_publisher.publish(msg);
            }
            
        }

        if (m_publish_termination_time)
        {

            std_msgs::Float64 d;
            d.data = m_goal_result->elapsed;
            m_pick_time.publish(d);
        }

        m_state = STATES::ST_PROJECT_PULL;

        if (m_drop_along)
        {

            if (m_ignore_twist_state)
            {
                m_profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC;   
            }
            else
            {
                m_profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST;   
            }
        
        }
        else
        {

            if (m_ignore_twist_state)
            {
                m_profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP;
            }
            else
            {
                m_profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP;
            }

        }

        m_last_state = STATES::ST_PROJECT_PULL;
        return;
    }
    else
    {

        if (m_abort_condition == _abort_conditions_.COLLISION_VIOLATION_D2D)
        {
            if (!select_id_info.second)
            {
                m_weed_collision_point_checker.addVisitedPoint(target_id);
                m_weed_attempted_previous_point_checker.removeVisitedPoint(target_id);
            }
            else
            {
                m_crop_collision_point_checker.addVisitedPoint(target_id);
                m_crop_attempted_previous_point_checker.removeVisitedPoint(target_id);
            }
            
            if (m_publish_statistics)
            {
                std_msgs::UInt32 msg;
                msg.data = target_id;
                if (!select_id_info.second)
                {
                    m_collision_error_weed_publisher.publish(msg);
                }
                else
                {
                    m_collision_error_crop_publisher.publish(msg);
                }
                
            }
        }
        else
        {
            if (!select_id_info.second)
            {
                m_weed_collision_point_checker.clearPostedLandmarks();
            }
            else
            {
                m_crop_collision_point_checker.clearPostedLandmarks();
            }
            
            if (m_publish_statistics)
            {
                std_msgs::UInt32 msg;
                msg.data = target_id;
                if (!select_id_info.second)
                {
                    m_general_error_weed_publisher.publish(msg);
                }
                else
                {
                    m_general_error_crop_publisher.publish(msg);
                }
                
            }
        }

        m_state = STATES::ST_PROJECT_PULL;
        m_last_state = STATES::ST_PROJECT_PULL;
        return;
    }
}

void Controller::state_idle()
{

    if (!m_user_pass_idle)
    {
        return;
    }

    m_weed_collision_point_checker.clearPostedLandmarks();
    m_crop_collision_point_checker.clearPostedLandmarks();

    std::vector<int> working_area_weed_measurement_index;
    std::vector<int> working_area_crop_measurement_index;

    {
        std::lock_guard<std::mutex> scoped_lock(m_overhead_measurement_lock);
        
        updatePoints(m_overhead_weed_measurements, 
                        working_area_weed_measurement_index,
                        m_weed_attempted_previous_point_checker,
                        m_weed_abandoned_previous_point_checker,
                        m_weed_collision_point_checker
                    );
        
        if (m_thinning)
        {
            updatePoints(m_overhead_crop_measurements, 
                         working_area_crop_measurement_index,
                         m_crop_attempted_previous_point_checker,
                         m_crop_abandoned_previous_point_checker,
                         m_crop_collision_point_checker
                        );
        }
    }

    bool nz_weed = working_area_weed_measurement_index.size() > 0;
    bool nz_crop = working_area_crop_measurement_index.size() > 0;

    if (nz_weed || nz_crop)
    {
        if (m_ignore_twist_state)
        {
            if (m_drop_along)
            {
                m_profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE;
            }
            else
            {
                m_profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP;
            }
        
        }
        else
        {
            
            if (m_drop_along)
            {
                m_profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST;
            }
            else
            {   
                m_profile_type = nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP;
            }
                
        }

        m_state = STATES::ST_PROJECT_PULL;
        m_last_state = STATES::ST_IDLE;
    }

    return;
}

void Controller::pause_robot(bool pause, bool force)
{

    if (m_pause_robot_client->isServerConnected())
    {
        if ((m_robot_paused != pause) || force)
        {
            nexus_pause_control::PauseGoal goal;
            goal.pause = pause;
            m_robot_paused = pause;
            m_pause_robot_client->sendGoalAndWait(goal);
        }
    }
    
}

void Controller::state_error()
{
    
    if (m_error_counter > 5)
    {
        pause_robot(true);
        std_msgs::String msg;
        msg.data = _abort_conditions_.to_string(m_abort_condition);
        m_error_text_publisher.publish(msg);
        ROS_ERROR_THROTTLE(1.0, "[Controller]: %s: STATES::ST_ERROR: Has paused the robot because it fails to exit error state", m_delta_frame_name.c_str());
    }
    
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    m_state = STATES::ST_GO_TO_REST;
    m_last_state = STATES::ST_ERROR;

    m_error_counter++;
    return;
}
