#ifndef TIME_PROJECTOR_H_
#define TIME_PROJECTOR_H_

#include <ros/ros.h>
#include <tf/transform_listener.h>
#include "helper.h"
#include "target_projection.hpp"
#include "trajectory_interface.h"
#include "nexus_action_service_definition/TrajectoryAction.h"

class TimeProjector
{
public:
    TimeProjector();
    ~TimeProjector();
    //TimeProjector(const TimeProjector& other);


    bool getPredictedTime(const geometry_msgs::Point &delta_pose, const double &x, const double &y, const double &z, uint8_t profile_type, const std::vector<double> &max_velocity, const std::vector<double> &max_acceleration, const Eigen::VectorXd &lin_vel, const Eigen::VectorXd &ang_vel, double &expected_duration, double& total_duration, uint8_t& abort_condition, bool full_trajectory);
    bool populateThreeStageTrajectory(
        nexus_types::Trajectory& deploy_trajectory, 
        uint8_t& abort_condition,
        const std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>& orders,
        const Vec3& from,
        const Vec3& to,
        const double& go_up_height_x,
        const double& go_up_height_y,
        const double& go_up_height_z,
        const int& go_up_resolution);
        
    std::shared_ptr<nexus_trajectory::TrajectoryInterface> m_trajectory_interface;

    double m_padding_time;

    bool m_bag_test_mode;
    bool m_sim_mode;
    bool m_exhaustive_debug_time_projector;
    
private:
    double m_erroneous_number = 10;

    //ros::NodeHandle &m_nh;
    //ros::NodeHandle &m_pnh;

    Vec3 m_rest_position;
    std::string m_delta_frame_name;

    int m_resolution;
    int m_twist_resolution;
    double m_go_up_height_x;
    double m_go_up_height_y;
    double m_go_up_height_z;
    int m_go_up_resolution;

    bool m_publish_termination_time;
    bool m_drop_along;
    bool m_ignore_twist_state;
    std_msgs::Float64 project_msg;
    double m_projection_time;

    const std::vector<TRAJECTORY_PROCESSING_ORDER> m_spline_processing_order = {TRAJECTORY_PROCESSING_ORDER::SPLINE, TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS, TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY};
    const std::vector<TRAJECTORY_PROCESSING_ORDER> m_straight_processing_order = {TRAJECTORY_PROCESSING_ORDER::LINSPACE, TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS, TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY};
    const std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>> m_spline_twist_up_processing_order = {{{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                                        TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                        TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                        TRAJECTORY_PROCESSING_ORDER::IMPOSE_CONSTANT_TWIST},
                                                                                                    {
                                                                                                        TRAJECTORY_PROCESSING_ORDER::LINSPACE,
                                                                                                        TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                        TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                    }}};
                                                                                                                     
};

#endif
