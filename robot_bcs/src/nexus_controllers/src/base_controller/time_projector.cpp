#include "time_projector.h"
#include "helper.h"

TimeProjector::TimeProjector()
{

    ros::NodeHandle m_pnh("~");
    m_pnh.param<bool>("bag_test_mode", m_bag_test_mode, false);
    m_pnh.getParam("delta_frame_name", m_delta_frame_name);
    m_pnh.param<double>("padding_time", m_padding_time, 0.0);
    m_pnh.param<bool>("sim_mode", m_sim_mode, false);

    m_pnh.param<bool>("publish_termination_time", m_publish_termination_time, false);
    m_pnh.param<bool>("drop_along", m_drop_along, false);
    m_pnh.param<bool>("ignore_twist_state", m_ignore_twist_state, false);
    m_pnh.param<double>("projection_time", m_projection_time, 0.2);
    m_pnh.param<bool>("exhaustive_debug_time_projector", m_exhaustive_debug_time_projector, false);

    double rest_position_x;
    m_pnh.param<double>("rest_position_x", rest_position_x, 0);

    double rest_position_y;
    m_pnh.param<double>("rest_position_y", rest_position_y, 0);

    double rest_position_z;
    m_pnh.param<double>("rest_position_z", rest_position_z, -0.58);

    m_rest_position = Vec3(rest_position_x, rest_position_y, rest_position_z);

    if (m_drop_along)
    {
        if (m_ignore_twist_state)
        {
            m_resolution = 15;
        }
        else
        {
            m_resolution = 11;
            m_twist_resolution = 4;
        }
    }
    else
    {
        if (m_ignore_twist_state)
        {
            m_resolution = 12;
        }
        else
        {
            m_resolution = 8;
            m_twist_resolution = 4;
        }   
    }
      
    m_go_up_resolution = 4;

    m_pnh.param<double>("go_up_height_z", m_go_up_height_z, 0.075);

    m_trajectory_interface = std::make_shared<nexus_trajectory::TrajectoryInterface>(m_delta_frame_name);
    m_trajectory_interface->preparteBaseDeltaTransformation();
    m_trajectory_interface->setExhaustiveDebug(m_exhaustive_debug_time_projector);
}

// Destructor
TimeProjector::~TimeProjector() {
}

bool TimeProjector::getPredictedTime(const geometry_msgs::Point &delta_pose, 
                                     const double &x, const double &y, const double &z, 
                                     uint8_t profile_type, const std::vector<double> &max_velocity, const std::vector<double> &max_acceleration, 
                                     const Eigen::VectorXd &lin_vel, const Eigen::VectorXd &ang_vel, 
                                     double &expected_duration, double& total_duration, 
                                     uint8_t& abort_condition,
                                     bool full_trajectory)
{

    m_trajectory_interface->setParameterizeConfig(max_velocity, max_acceleration, m_resolution);

    std::vector<Vec3> control_points;
    if (profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_STRAIGHT)
    {
        m_trajectory_interface->setLineSpaceConfig(m_resolution);

        bool ret;

        nexus_types::Trajectory trajectory;

        ret = m_trajectory_interface->get_trajectory(trajectory, Vec3(delta_pose.x, delta_pose.y, delta_pose.z), Vec3(x, y, z), abort_condition, m_straight_processing_order);

        if (!ret)
        {
            return false;
        }

        expected_duration = trajectory.getSplineDuration();
        if (full_trajectory)
        {
            total_duration = trajectory.getTotalDuration();
        }
        return true;
    }
    else
    {
        Vec3 from = Vec3(delta_pose.x, delta_pose.y, delta_pose.z);
        Vec3 to = Vec3(x, y, z);
        double go_up_height_z;

        if (
            profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST ||
            profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC)
        {
            go_up_height_z = m_go_up_height_z;
            double z_up = z + go_up_height_z;
            if (z_up > (-padded_Z_tw))
            {
                z_up = -padded_Z_tw;
                go_up_height_z = z_up - z;
            }
        
        }
        else if (full_trajectory || 
            profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP ||
            profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP)
        {
            go_up_height_z = m_rest_position[2] - z;

            if (go_up_height_z <= 0)
            {
                ROS_FATAL("%s calculated go up height invalid!", m_delta_frame_name.c_str());
                go_up_height_z = 0;
            }
        }

        if (
            profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC_TWIST ||
            profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_PARABOLIC 
            )
        {
            nexus_trajectory::getRegularParabolic(control_points, from, to, go_up_height_z);
        }
        else if (
                 profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST_UP || 
                 profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_UP ||
                 profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE_TWIST ||
                 profile_type == nexus_action_service_definition::TrajectoryGoal::TYPE_SPLINE)   
        {
            nexus_trajectory::getRegularSpline(control_points, from, to);
        }
        else
        {
            throw std::runtime_error("invalid profile type");
        }

        m_trajectory_interface->setSplineConfig(control_points, m_resolution);

        if (full_trajectory)
        {
            double t_acc = 0.25 * m_projection_time;
            Eigen::VectorXd twist(6);
            twist << ang_vel[0], ang_vel[1], ang_vel[2], lin_vel[0], lin_vel[1], lin_vel[2];           
            m_trajectory_interface->setTwistGripperConfig(twist, m_projection_time, m_twist_resolution, t_acc);        
        }

        bool ret;

        nexus_types::Trajectory trajectory;

        if (full_trajectory)
        {
            ret = populateThreeStageTrajectory(
                trajectory, 
                abort_condition,
                m_spline_twist_up_processing_order,
                from,
                to,
                0,
                0,
                go_up_height_z,
                m_go_up_resolution);
            
        }
        else
        {
            ret = m_trajectory_interface->get_trajectory(trajectory, Vec3(), Vec3(), abort_condition, m_spline_processing_order);
        }
        
        if (!ret)
        {
            return false;
        }

        expected_duration = trajectory.getSplineDuration();

        if (full_trajectory)
        {
            total_duration = trajectory.getTotalDuration();
        }
        return true;
    }
}

bool TimeProjector::populateThreeStageTrajectory(
    nexus_types::Trajectory& deploy_trajectory, 
    uint8_t& abort_condition,
    const std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>& orders,
    const Vec3& from,
    const Vec3& to,
    const double& go_up_height_x,
    const double& go_up_height_y,
    const double& go_up_height_z,
    const int& go_up_resolution)
{
    assert (orders.size() == 2);
    bool ret = m_trajectory_interface->get_trajectory(deploy_trajectory, from, to, abort_condition, orders[0]);
    
    if (ret) 
    {
        m_trajectory_interface->setParameterizeResolution(go_up_resolution);
        m_trajectory_interface->setLineSpaceConfig(go_up_resolution);  
    
        Vec3 final_pos(deploy_trajectory.getFinalPosition());
        final_pos += Vec3(go_up_height_x, go_up_height_y, go_up_height_z);

        nexus_types::Trajectory stitched_trajectory;
        ret = m_trajectory_interface->get_trajectory(stitched_trajectory, deploy_trajectory.getFinalPosition(), final_pos, abort_condition, orders[1]);
        
        if (ret)
        {
            m_trajectory_interface->stitch_trajectories(deploy_trajectory, stitched_trajectory);
        }
    }

    return ret;
}
