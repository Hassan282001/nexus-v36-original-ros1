#ifndef DELTA_CONTROLLER_H_
#define DELTA_CONTROLLER_H_

#include <ros/ros.h>
#include <tf/transform_listener.h>

#include "previous_point_checker.h"
#include <nexus_msgs/intArray.h>

#include "geometry_msgs/PointStamped.h"
#include <nanoflann.hpp>

#include <actionlib/client/simple_action_client.h>
#include <actionlib/client/terminal_state.h>

#include <nexus_pause_control/PauseAction.h>
#include <nexus_pause_control/PauseGoal.h>

#include "nexus_msgs/objectPoint.h"
#include "nexus_msgs/objectPoints.h"
#include <atomic>
#include <thread>
#include "codian_manager.h"
#include <kinematics.hpp>
#include "kd.h"
#include "trajectory_interface.h"
#include "helper.h"
#include <queue>

#include "nexus_action_service_definition/floatArray.h"
#include "nexus_action_service_definition/floatArrays.h"
#include "nexus_action_service_definition/TrajectoryAction.h"
#include "nexus_action_service_definition/GripperAction.h"
#include "nexus_action_service_definition/BlowAction.h"

#include <kinematics_constants.hpp>
#include <action_service_utility.h>
#include <get_trajectory_goal.h>

#include <std_msgs/Bool.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Int16.h>
#include <std_msgs/UInt32.h>

#include <mutex>
#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>

#include <future>
#include <boost/filesystem.hpp>

#include <nexus_action_service_definition/pauseRequest.h>
#include <nexus_action_service_definition/pauseResponse.h>
#include <nexus_action_service_definition/pause.h>
#include <nexus_action_service_definition/purge.h>
#include <nexus_action_service_definition/purgeRequest.h>
#include <nexus_action_service_definition/purgeResponse.h>
#include <nexus_action_service_definition/floatArray.h>
#include <nexus_action_service_definition/floatArrays.h>

#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include "moving_average.h"

#include <std_msgs/String.h>

#include "time_projector.h"
#include "nexus_controllers/userPassIdle.h"
#include "abort_conditions.h"
#include <std_msgs/String.h>
#include "gripper_optimization.hpp"
#include "velocity_buffer.h"

#include <nexus_delta_setter/getDeltaActivity.h>
#include <nexus_delta_setter/getDeltaActivityRequest.h>
#include <nexus_delta_setter/getDeltaActivityResponse.h>
#include "grid_sampler.h"
#include "grid_search.h"

#include "target_prioritization.h"

template <typename R>
bool is_ready(std::future<R> const &f)
{

    return f.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

class Controller
{
public:
    enum CONTROLLER_TYPES
    {
        C_ONESTEP
    };

    Controller(ros::NodeHandle &, ros::NodeHandle &, CONTROLLER_TYPES);
    virtual ~Controller();

    enum STATES
    {
        ST_IDLE,
        ST_PROJECT_PULL,
        ST_GO_TO_REST,
        ST_ERROR
    };

    enum VELOCITY_PROJECT_SETTING
    {
        V_FULL,
        V_X,
        V_X_YAW,
        V_X_Y_YAW,
        V_EXCEPT_Z
    };

    enum GRID_SAMPLER_RETURN_CONDITION
    {
        NONE,
        EXCEPTION,
        WORKING_AREA,
        LOGIC
    };

    std::string fullStateToString(STATES state)
    {
        switch (state)
        {
            case STATES::ST_IDLE:
                return std::string("ST_IDLE");
            case STATES::ST_PROJECT_PULL:
                return std::string("ST_PROJECT_PULL");
            case STATES::ST_GO_TO_REST:
                return std::string("ST_GO_TO_REST");
            case STATES::ST_ERROR:
                return std::string("ST_ERROR");
            default:
                throw std::runtime_error("invalid state");
        }
    }

    bool readParams();

    std::mutex m_delta_pose_lock;
    std::mutex m_odom_lock;
    std::mutex m_overhead_measurement_lock;
    std::mutex m_prune_mutex;
    
    void publishState();

    bool userPassIdleCb(nexus_controllers::userPassIdle::Request &rqt, nexus_controllers::userPassIdle::Request &resp);

    bool m_shutdown;

    bool legacyPrediction(const uint32_t measurement_id,
			     	               PreviousPointChecker& abandoned_previous_point_checker,
                                   ros::Publisher& abandoned_publisher,
                                   double &t_spline,
                                   double& total_duration,
                                   double &x, double &y, double &z,
                                   const Eigen::VectorXd &lin_vel,
                                   const Eigen::VectorXd &ang_vel);

    GRID_SAMPLER_RETURN_CONDITION gridSamplerPrediction(double& x, double& y, double& z,
                                double &t_spline,
                                const Eigen::VectorXd &lin_vel);

    bool predictAndProject(const uint32_t measurement_id,
			     	               PreviousPointChecker& abandoned_previous_point_checker,
                                   ros::Publisher&,
                                   double &t_spline,
                                   double& total_duration,
                                   const double &orig_x, const double &orig_y, const double &orig_z,
                                   double &x, double &y, double &z,
                                   const Eigen::VectorXd &lin_vel,
                                   const Eigen::VectorXd &ang_vel,
                                   const ros::Time &reference_stamp);

    void transformStaticPoint(const double &x, const double &y, const double &z, const std::string &from, const std::string &to, geometry_msgs::PointStamped &point_out) const;

protected:
    void overhead_measCB(const nexus_msgs::objectPoints::ConstPtr &, const nexus_msgs::objectPoints::ConstPtr &);

    bool goToRestPosition(bool, bool);

    void updatePoints(nexus_msgs::objectPoints &measurements, std::vector<int> &working_area_measurement_index,
                     PreviousPointChecker&,
                     PreviousPointChecker&,
                     PreviousPointChecker&);

    int getNearestToGripper(const nexus_msgs::objectPoints &measurements, const std::vector<int> &working_area_measurement_index);
    int getRandomNextPoint(const nexus_msgs::objectPoints &measurements, const std::vector<int> &working_area_measurement_index);
    //int getFurthestBack(const nexus_msgs::objectPoints &measurements, const std::vector<int> &working_area_measurement_index);
    std::pair<int, bool> getFurthestBack(const nexus_msgs::objectPoints& weed_measurements, 
                                         const std::vector<int>& working_area_weed_measurement_index, 
                                         const nexus_msgs::objectPoints& crop_measurements, 
                                         const std::vector<int>& working_area_crop_measurement_index, 
                                         bool thinning);

    void state_goToRest();
    void state_projectPull();
    void state_idle();
    void state_error();

    bool findGripperNeighbors(const nexus_msgs::objectPoints&, const nexus_msgs::objectPoints&, const int idx, std::vector<int>& weed_index, std::vector<int>& crop_index, const std::vector<int>& ) const;

    void sendTrajectory(double x, \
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
                        const int& go_up_resolution, \
                        bool collision_avoidance = true, \
                        const std::vector<Vec3>& control_points = std::vector<Vec3>(),\
                        const double& gripper_target = 0.0, \
                        bool check_working_area = true,\
                        bool publish_termination_time = false,\
                        bool trigger_gripper = false,\
                        bool open_gripper = false,
                        bool use_blow = false,
                        bool final_duration = false,
                        const double& total_duration = 0.0,
                        const double& spline_duration = 0.0,
                        std::string target_class = "",
                        uint32_t target_id = -1);
                    
    void sendVisualization(const tf::Vector3& target, const std_msgs::ColorRGBA& color, const double& lifetime);
    void deleteVisualization();

    void trajDoneCb(const actionlib::SimpleClientGoalState &state, const nexus_action_service_definition::TrajectoryResultConstPtr &result);
    void activeCb();

    std::vector<double> getBaseTwist();
    void getProjectionVelocity(Eigen::VectorXd& lin_vel, Eigen::VectorXd& ang_vel, const ros::Time &reference_stamp);

    bool moveCommand(const double &x,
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
                     bool collision_avoidance = true,
                     bool check_working_area = true,
                     double gripper_target = 0.0,
                     bool gripper_rotate = false,
                     bool publish_termination_time = false,
                     bool trigger_gripper = false,
                     bool open_gripper = false,
                     bool use_blow = false,
                     bool final_duration = false,
                     const double& total_duration = 0.0,
                     const double& spline_duration = 0.0,
                     std::string target_class = "",
                     uint32_t target_id = -1);


    void gripCommand(bool) const;
    void blowCommand(bool blow, bool wait) const;

    bool stageOneProject(const ros::Time& reference_stamp, 
                                 const Eigen::VectorXd &lin_vel,
                                 const Eigen::VectorXd &ang_vel,
                                 double& x, double& y, double& z, const uint32_t weed_measurement_id, PreviousPointChecker& abandoned_previous_point_checker, ros::Publisher&);

    bool stageTwoProject(
                        const double& t_spline,
                        const Eigen::VectorXd &lin_vel,
                        const Eigen::VectorXd &ang_vel,
                        double& x, double& y, double& z, const uint32_t measurement_id, PreviousPointChecker& abandoned_previous_point_checker, ros::Publisher&);

    bool predict(double &x, double &y, double &z, 
                    const Eigen::VectorXd &lin_vel,
                    const Eigen::VectorXd &ang_vel,
                    double &t_spline,
                    double& total_duration,
                    const uint32_t measurement_id,
                    PreviousPointChecker& abandoned_previous_point_checker,
                    ros::Publisher&,
                    bool full_trajectory
                );

    bool pauseWeedingCB(nexus_action_service_definition::pause::Request &rqt, nexus_action_service_definition::pause::Response &resp);
    void setupDdreconfigureParams();

    void abandonProjectPull(const uint32_t measurement_id, PreviousPointChecker& abandoned_previous_point_checker, ros::Publisher& );
    void attemptProjectPull(const uint32_t measurement_id, PreviousPointChecker& abandoned_previous_point_checker, ros::Publisher& );
    
    bool purgePPCCB(nexus_action_service_definition::purge::Request &rqt, nexus_action_service_definition::purge::Response &resp);

    void use_gripper_cb(bool value);
    void useBlowCB(bool value);
    void odomCb(const nav_msgs::OdometryConstPtr &msg);
    void deltaCb(const geometry_msgs::PointConstPtr &msg);

    void pause_robot(bool pause, bool force = false);

    void go_up_height_z_CB(double value);
    void weedingStateCB(const std_msgs::Bool& msg);
    void projectionTimeCB(double value);
    void timeGripperOffsetCB(double value);

    void timeOpenGripperOffsetCB(double value);
    
    bool m_sample_random;
    uint8_t m_profile_type;

    STATES m_state;
    STATES m_last_state;
    CONTROLLER_TYPES m_type;

    bool m_use_gripper;
    bool m_use_blow;
    bool m_exhaustive_debug = false;
    bool m_time_debug = false;
    bool m_debug;
    
    bool m_weeding_paused;

    std::shared_ptr<GridSearch> m_grid_search;
    bool m_duration_from_file;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_pause_control::PauseAction>> m_pause_robot_client;
    bool m_robot_paused = false;

    bool m_thinning;

    PreviousPointChecker m_weed_attempted_previous_point_checker;
    PreviousPointChecker m_weed_collision_point_checker;
    PreviousPointChecker m_weed_abandoned_previous_point_checker;

    PreviousPointChecker m_crop_attempted_previous_point_checker;
    PreviousPointChecker m_crop_collision_point_checker;
    PreviousPointChecker m_crop_abandoned_previous_point_checker;

    double m_time_gripper_offset;
    double m_time_open_gripper_offset;
    double m_time_blow_offset;
    double m_blow_time;

    std::string m_robot_name;
    bool m_sim_mode;
    bool m_predict_trajectory_times;

    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;

    tf::TransformListener m_listener;

    double m_max_gripper_acceleration;

    int m_go_up_resolution;

    std::vector<double> m_max_acceleration;
    std::vector<double> m_rest_max_acceleration;
    std::vector<double> m_max_velocity;

    GripperOptimization m_gripper_optimizer;

    std::vector<int> m_overhead_working_area_measurement_index;

    nexus_msgs::objectPoints m_overhead_weed_measurements;
    nexus_msgs::objectPoints m_overhead_crop_measurements;

    bool m_gripper_optimization;
    bool m_gripper_optimize_rotation;

    double m_gripper_length;

    bool m_dry_run;

    Vec3 m_rest_position;

    double m_gripper_offset_x, m_gripper_offset_y, m_gripper_offset_z;

    ros::ServiceClient m_delta_setter_client;

    std::string m_delta_frame_name;
    std::string m_delta_gripper_frame_name;
    std::string m_delta_end_effector_frame_name;

    bool m_ignore_twist_state;
    
    ros::Time m_overhead_current_stamp;

    bool m_publish_statistics;
    ros::Publisher m_abandoned_weed_publisher;
    ros::Publisher m_commanded_weed_publisher;
    ros::Publisher m_attempted_weed_publisher;
    ros::Publisher m_collision_error_weed_publisher;
    ros::Publisher m_general_error_weed_publisher;

    ros::Publisher m_abandoned_crop_publisher;
    ros::Publisher m_commanded_crop_publisher;
    ros::Publisher m_attempted_crop_publisher;
    ros::Publisher m_collision_error_crop_publisher;
    ros::Publisher m_general_error_crop_publisher;

    double m_go_up_height_z;

    tf::StampedTransform m_rotation_only;

    tf::Vector3 m_delta_zero_twist_vector;
    
    uint16_t m_resolution;
    uint16_t m_twist_resolution;

    double m_gripper_pad;
    double m_projection_time;

    CodianManager m_codian_manager;

    bool m_project_time;

    bool m_user_input;
    bool m_user_pass_idle;

    ros::ServiceServer m_user_pass_idle_input;

    bool m_visualize_target;
    ros::Publisher m_target_viz_pub;

    std::atomic_bool m_trajectory_active;

    uint8_t m_abort_condition = _abort_conditions_.NONE;

    bool m_collision_avoidance;

    const double pi_div_2 = M_PI / 2;

    bool m_pick_on_loop;
    bool m_publish_termination_time;

    std::shared_ptr<TimeProjector> m_time_projector;
    ros::Publisher m_pick_time;

    typedef message_filters::sync_policies::ExactTime<nexus_msgs::objectPoints, nexus_msgs::objectPoints> m_exact_policy;
    message_filters::Synchronizer<m_exact_policy> *m_overhead_exact_synchronizer;

    message_filters::Subscriber<nexus_msgs::objectPoints> m_overhead_weed_sub;
    message_filters::Subscriber<nexus_msgs::objectPoints> m_overhead_crop_sub;

    ros::Subscriber m_odom_sub;

    ros::Subscriber m_delta_sub;

    std::unique_ptr<actionlib::SimpleClientGoalState> m_goal_state;
    std::unique_ptr<nexus_action_service_definition::TrajectoryResult> m_goal_result;

    bool m_really_send;
    int m_error_counter = 0;

    geometry_msgs::Point pose_msg;
    std::optional<geometry_msgs::Point> m_delta_pose;
    std::optional<nav_msgs::Odometry> m_odom;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::TrajectoryAction>> m_trajectory_client;
    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::GripperAction>> m_gripper_client;
    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::BlowAction>> m_blow_client;

    ros::ServiceServer m_service_pauseWeeding;
    ros::ServiceServer m_purge_ppc;
    ros::Subscriber m_weeding_state_subscriber;
    
    double m_wait_time_thread_pad;

    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> p_ddr;

    Moving_Average<double, double, 5> m_vx_average;
    Moving_Average<double, double, 5> m_vy_average;
    Moving_Average<double, double, 5> m_vz_average;
    Moving_Average<double, double, 5> m_vroll_average;
    Moving_Average<double, double, 5> m_vpitch_average;
    Moving_Average<double, double, 5> m_vyaw_average;

    bool m_use_average_velocity_projection;
    bool m_use_velocity_buffer;

    std::shared_ptr<VelocityBuffer> m_velocity_buffer;

    VELOCITY_PROJECT_SETTING m_velocity_projection_setting;

    ros::Publisher m_state_publisher;
    ros::Publisher m_error_text_publisher;
    bool m_drop_along;

    TargetPrioritization m_target_prioritization;

};

#endif
