#include "trajectory_interface.h"

namespace nexus_trajectory
{

    TrajectoryInterface::TrajectoryInterface(const std::string &delta_frame_name) : m_delta_frame_name(delta_frame_name)
    {
        ros::NodeHandle pnh("~");
        pnh.param<std::string>("debug_folder_name", p_debug_folder_name, "");

        m_codian_manager.registerCodian(m_delta_frame_name);
        td4_codian_ = std::make_shared<TD4_Codian>(m_codian_manager.getDeltaWallCoordinate(), m_codian_manager.getDeltaWallShrunkCoordinate());
        m_spline_curve = std::make_shared<Spline<Vec3, double>>(3, spline::eOPEN_UNIFORM);
    };

    TrajectoryInterface::~TrajectoryInterface(){};

    void TrajectoryInterface::write_to_file(const Trajectory &trajectory)
    {
        std::ofstream myfile;
        myfile.open(p_debug_file_name);
        myfile << trajectory;
        myfile.close();
    }

    std::string TrajectoryInterface::getFileName()
    {
        return p_debug_file_name;
    }

    bool TrajectoryInterface::get_gripper_points(Trajectory &trajectory, const double &max_acceleration)
    {

        double proposed_dt = m_gripper_pad * trajectory.getSplineDuration();
        double t_diff = trajectory.getSplineDuration() - proposed_dt;
        double t_start = t_diff / 2;
        double t_end = t_start + proposed_dt;

        int index_start;
        for (int i = 0; i < trajectory.times.size(); i++)
        {

            if (trajectory.times[i] >= t_start)
            {
                index_start = i;
                break;
            }
        }

        int index_end;
        for (int i = index_start; i < trajectory.times.size(); i++)
        {
            if (trajectory.times[i] >= t_end)
            {
                index_end = i;
                break;
            }
        }

        if ((index_end - index_start) < 2)
        {
            return false;
        }

        double dt = trajectory.times[index_end] - trajectory.times[index_start];

        bool ret = point_to_point_constant_gripper_function(trajectory, m_current_gripper_pos, m_target_gripper_pos, dt, E_P2P_METHOD::QUINTIC, index_start, index_end, max_acceleration);
        return ret;
    }

    bool TrajectoryInterface::get_trajectory(Trajectory &trajectory, const Vec3 &start, const Vec3 &end, uint8_t &abort_condition, const std::vector<TRAJECTORY_PROCESSING_ORDER> &processing_order)
    {

        bool ret = true;
        std::vector<TRAJECTORY_PROCESSING_ORDER>::const_iterator it = processing_order.begin();

        if (!(processing_order.size()))
        {
            ROS_FATAL("no processing order specified!");
            abort_condition = _abort_conditions_.INVALID_PROCESSING_SEQUENCE;
            return false;
        }

        double start_t, end_t;

        while (it != processing_order.end())
        {

            if ((*it) == TRAJECTORY_PROCESSING_ORDER::LINSPACE)
            {

                if (time_debug)
                    start_t = ros::Time::now().toSec();

                linspace_function(trajectory, start, end, linspace_config_.getResolution());
                if (exhaustive_debug)
                {
                    std::cout << "\n[TrajectoryInterface]: linspace" << '\n';
                    std::cout << trajectory;
                }

                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::LINSPACE %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::GRIPPER)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                bool ret = point_to_point_gripper_function(trajectory, m_current_gripper_pos, m_target_gripper_pos, gripper_config.getAcceleration(), E_P2P_METHOD::QUINTIC, 0, gripper_config.getResolution() - 1);

                if (!ret)
                {
                    ROS_ERROR("[TrajectoryInterface]: gripper: Failed");
                    abort_condition = _abort_conditions_.GRIPPER_ACCELERATION_VIOLATED;
                    return false;
                }

                if (exhaustive_debug)
                {
                    std::cout << "\n[TrajectoryInterface]: gripper" << '\n';
                    std::cout << trajectory;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::GRIPPER %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::COLLISION_CHECK)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                assert(m_collision_checker != nullptr);
                assert(m_mutex != nullptr);

                bool status;
                {
                    std::lock_guard<std::mutex> scoped_lock(*m_mutex);
                    trajectory.start_time = ros::Time::now();
                    status = m_collision_checker->update_traj(trajectory, m_collision_config.getIndex(), m_collision_config.isJustUpdate());
                }

                if (!status)
                {
                    CollisionCheck::COLLISION_CAUSE cause = m_collision_checker->getCause(m_collision_config.getIndex());

                    if (cause == CollisionCheck::COLLISION_CAUSE::EE_TO_NOGO)
                    {
                        abort_condition = _abort_conditions_.COLLISION_VIOLATION_WALL;
                    }
                    else if (cause == CollisionCheck::COLLISION_CAUSE::EE_TO_LINK
                        ||   cause == CollisionCheck::COLLISION_CAUSE::LINK_TO_EE
                        ||   cause == CollisionCheck::COLLISION_CAUSE::LINK_TO_LINK
                        ||   cause == CollisionCheck::COLLISION_CAUSE::EE_TO_EE
                            )
                    {
                        abort_condition = _abort_conditions_.COLLISION_VIOLATION_D2D;
                    }

                    return false;
                }

                if (exhaustive_debug)
                {
                    std::cout << "\n[TrajectoryInterface]: collision_check" << '\n';
                    std::cout << trajectory;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::COLLISION_CHECK %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                
                TD4_Codian::INVERSE_KINEMATIC_RESULT res;
                if (!inverse_kinematic_function(trajectory, m_check_wa, res))
                {
                    if (res == TD4_Codian::INVERSE_KINEMATIC_RESULT::WALL_VIOLATION)
                    {
                        abort_condition = _abort_conditions_.WALL_VIOLATION;
                    }
                    else if (res == TD4_Codian::INVERSE_KINEMATIC_RESULT::WORKSPACE_VIOLATION)
                    {
                        abort_condition = _abort_conditions_.WORKSPACE_VIOLATION;
                    }
                    else if (res == TD4_Codian::INVERSE_KINEMATIC_RESULT::KINEMATIC_ERROR)
                    {
                        abort_condition = _abort_conditions_.KINEMATIC_ERROR;
                    }
                    
                    return false;
                }

                if (exhaustive_debug)
                {
                    std::cout << "\n[TrajectoryInterface]: inverse_kinematics" << '\n';
                    std::cout << trajectory;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::INVERSE_KINEMATICS %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::INVERSE_VELOCITY_KINEMATICS)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                if (!inverse_velocity_kinematic_function(trajectory))
                {
                    abort_condition = _abort_conditions_.KINEMATIC_ERROR;
                    return false;
                }

                if (exhaustive_debug)
                {
                    std::cout << "\n[TrajectoryInterface]: inverse_velocity_kinematics" << '\n';
                    std::cout << trajectory;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::INVERSE_VELOCITY_KINEMATICS %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::SPLINE)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                spline_function(trajectory, m_spline_config->getControlPoints(), m_spline_config->getResolution());

                if (exhaustive_debug)
                {
                    std::cout << "\n[TrajectoryInterface]: spline" << '\n';
                    std::cout << trajectory;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::SPLINE %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                assert(param_config_ != nullptr);

                bool ret = optimal_trajectory_function(trajectory, param_config_->getMaxVelocity(), param_config_->getMaxAcceleration(), param_config_->getSampleResolution());

                if (!ret)
                {
                    
                    abort_condition = _abort_conditions_.OPTIMAL_OPTIMIZATION_FAILED;
                    return false;
                }

                if (m_include_gripper)
                {
                    if (!get_gripper_points(trajectory, gripper_config.getAcceleration()))
                    {
                        ROS_ERROR("Failed to get gripper points");
                        abort_condition = _abort_conditions_.GRIPPER_ACCELERATION_VIOLATED;
                        return false;
                    }
                }

                if (exhaustive_debug)
                {
                    std::cout << "\n[TrajectoryInterface]: optimal_trajectory" << '\n';

                    std::cout << trajectory;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::OPTIMAL_TRAJECTORY %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                rad_to_count_function(trajectory, m_include_gripper);
                if (exhaustive_debug)
                {

                    std::cout << "\n[TrajectoryInterface]: rad_to_count" << '\n';
                    std::cout << trajectory;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::RAD_TO_COUNT %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                PVT_RESULT pvt_result;

                bool ret = prepare_for_pvt_function(trajectory, pvt_result);

                if (exhaustive_debug)
                {

                    std::cout << "\n[TrajectoryInterface]: prepare for pvt" << '\n';
                    std::cout << trajectory;
                }

                if (!ret)
                {
                  
                    if (pvt_result == PVT_RESULT::UPPER_BOUNDARY)
                    {
                        abort_condition = _abort_conditions_.PREPARE_FOR_PVT_FAILED_UPPER_BOUNDARY;
                    }
                    else if (pvt_result == PVT_RESULT::EMPTY)
                    {
                        abort_condition = _abort_conditions_.PREPARE_FOR_PVT_FAILED_EMPTY;
                    }

                    return false;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::PREPARE_FOR_PVT %f s", end_t - start_t);
            }
            else if ((*it) == TRAJECTORY_PROCESSING_ORDER::IMPOSE_CONSTANT_TWIST)
            {
                if (time_debug)
                    start_t = ros::Time::now().toSec();
                assert(m_twist_gripper_config != nullptr);

                bool ret = impose_constant_twist(trajectory, m_twist_gripper_config->getCurrentTwist(), m_twist_gripper_config->getResolution(), m_twist_gripper_config->getTime(), m_twist_gripper_config->getAccTime());

                if (!ret)
                {
                    abort_condition = _abort_conditions_.TWIST_EXTENSION_FAIL;
                    return false;
                }

                if (exhaustive_debug)
                {
                    std::cout << "\n[TrajectoryInterface]: impose constant twist" << '\n';
                    std::cout << trajectory;
                }
                if (time_debug)
                    end_t = ros::Time::now().toSec();
                if (time_debug)
                    ROS_INFO("[TrajectoryInterface]::IMPOSE_CONSTANT_TWIST %f s", end_t - start_t);
            }
            else
            {
                std::cout << (*it) << '\n';
                throw std::runtime_error("[TrajectoryInterface]: Unsupported processing step requested!");
            }

            it++;
        }

        if (!(trajectory.hasTotalDuration()))
        {
            if (trajectory.hasSplineDuration())
                trajectory.total_duration.emplace(trajectory.getSplineDuration());
            else if (trajectory.hasGripperDuration())
                trajectory.total_duration.emplace(trajectory.getGripperDuration());
        }

        if (!(trajectory.hasFinalPosition()))
        {
            if (trajectory.hasSplinePosition())
            {
                trajectory.total_final_position.emplace(trajectory.getSplinePosition());
            }
        }

        abort_condition = _abort_conditions_.NONE;
        return ret;
    }

}
