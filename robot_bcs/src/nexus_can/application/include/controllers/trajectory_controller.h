#ifndef TRAJECTORY_CONTROLLER_INTERFACE_H_
#define TRAJECTORY_CONTROLLER_INTERFACE_H_

#include "controllers/controller_base.h"

class TrajectoryController : public ControllerBase
{
public:
    TrajectoryController(ros::NodeHandle &, ros::NodeHandle &, kaco::Core &, const t_status_word_map &status_word_handlers, const t_interpolated_profile_map &interpolated_profiles, const int_map_type &, const int_map_type &gear_map, const bool_map_type &polarity_map, const double_map_type &homing_map, const std::string &delta_frame_name, const std::string &delta_ee_name, const double &loop_rate, std::shared_ptr<CollisionCheck> collision_check, std::shared_ptr<std::mutex> collision_mtx);
    ~TrajectoryController();

    Vec3 getDeltaPose()
    {
        return m_pose;
    }

    void waitForStop();
    bool isStop();

    uint8_t m_collision_index;

    struct STITCH_INFO
    {
        Vec3 to_spline;
        Vec3 to_final;
        double duration_spline;
        double duration_final = 0;
    };

    void startActionServer();

    enum class PROCESSING_ORDER : uint8_t
    {
        SPLINE_COLLISION,
        SPLINE,
        SPLINE_UP,
        SPLINE_UP_COLLISION,
        SPLINE_STITCH_CONSTANT_COLLISION,
        SPLINE_STITCH_CONSTANT,
        SPLINE_STITCH_CONCATENATE_UP_COLLISION,
        SPLINE_STITCH_CONCATENATE_UP,
        STRAIGHT_COLLISION,
        STRAIGHT,
        GRIPPER_ONLY,

    };

    bool populateSingleStageTrajectory(
        nexus_types::Trajectory &deploy_trajectory,
        uint8_t &abort_condition,
        const std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>> &orders,
        const Vec3 &from,
        const Vec3 &to);

    bool populateThreeStageTrajectory(
        nexus_types::Trajectory &deploy_trajectory,
        uint8_t &abort_condition,
        const std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>> &orders,
        const Vec3 &from,
        const Vec3 &to,
        const double &go_up_height_x,
        const double &go_up_height_y,
        const double &go_up_height_z,
        const int &);

protected:
    bool send(const std::vector<uint8_t> &indices_to_include, bool);
    bool wait(const STITCH_INFO& stitch_info, 
                    double wait_time_thread_pad, bool trigger_gripper, 
                    bool publish_termination_time, const double time_gripper_offset, 
                    bool open_gripper, const double time_open_gripper_offset_percentage, 
                    bool use_blow, const double blow_time, double time_blow_offset,
                    bool final_duration);

    bool pushBytes(nexus_types::Trajectory &, const std::vector<uint8_t> &);
    void setTimeout(const double &timeout);

    std::atomic_bool m_moving;
    std::atomic_bool m_disable_gripper_commands;

    ros::Publisher m_pose_publisher;
    ros::Publisher m_heartbeat_publisher;
    ros::Publisher m_j1_publisher;
    ros::Publisher m_j2_publisher;
    ros::Publisher m_j3_publisher;

    double m_trajectory_start_time;
    double m_goal_reached_time;

    tf::Quaternion m_q;

    ros::Publisher m_gripper_angle_publisher;

    bool m_got_pose;
    int_map_type m_id_to_index;

    std::unordered_map<uint8_t, std::shared_ptr<EnDat21_EncoderValue>> m_converters;

    t_status_word_map m_status_word_handlers;
    t_interpolated_profile_map m_interpolated_profiles;
    std::atomic_bool m_retreive_thread_boolean;
    std::atomic_bool m_gripper_thread_boolean;

    double m_loop_rate;

    std::shared_ptr<nexus_trajectory::TrajectoryInterface> m_trajectory_interface;
    std::shared_ptr<codian_td4_kinematics::TD4_Codian> m_td4_codian;
    Vec3 m_pose;
    Vec3 m_working_pose;

    size_t m_num_joints;
    double m_gripper_pos_enc;
    
    std::mutex m_pose_mutex;
    double m_gripper_position_rad;
    bool m_include_gripper;
    std::string m_delta_frame_name;

    const double pi_div_2 = M_PI / 2;
    const double pi_div_2_plus_third = M_PI * 1.5/ 2;
    
    ros::Publisher m_time_publisher;

    kaco::Core &m_core;

    std::mutex m_cv_mutex;

private:
    void move(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal, const std::vector<uint8_t> &);
    void executeCB(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    void move_gripper(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal, const std::vector<uint8_t> &indices);
    bool checkVelocityAcceleration(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    bool checkProfileParameters(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal, int &resolution_pull);
    bool checkProjectionParameters(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    bool checkGripperParameters(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    bool getControlPoints(std::vector<Vec3> &control_points, const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    void sendAndWait(const Vec3& to, const std::vector<uint8_t>& indices, PROCESSING_ORDER order, const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    bool prepare_project(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    bool prepare_move(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);
    void limitGripper(double &gripper_target, const double &requested_target);
    bool getControlFromProvided(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal, std::vector<Vec3> &control_points);
    void gripper_only(const nexus_action_service_definition::TrajectoryGoalConstPtr &goal);

    actionlib::SimpleActionServer<nexus_action_service_definition::TrajectoryAction> m_action_server;
    std::shared_ptr<CollisionCheck> m_collision_checker;
    std::shared_ptr<std::mutex> m_collision_mtx;

    nexus_action_service_definition::TrajectoryFeedback m_action_feedback;
    nexus_action_service_definition::TrajectoryResult m_action_result;

    std::map<PROCESSING_ORDER, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>> m_processing_order_map =
        {

            {PROCESSING_ORDER::SPLINE_COLLISION, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                                         TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                         TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                         TRAJECTORY_PROCESSING_ORDER::COLLISION_CHECK,
                                                                                                         TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                         TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::SPLINE, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                               TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                               TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                               TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                               TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::SPLINE_STITCH_CONSTANT, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                                               TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                               TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                               TRAJECTORY_PROCESSING_ORDER::IMPOSE_CONSTANT_TWIST,
                                                                                                               TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                               TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::SPLINE_STITCH_CONSTANT_COLLISION, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                                                         TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                         TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                                         TRAJECTORY_PROCESSING_ORDER::IMPOSE_CONSTANT_TWIST,
                                                                                                                         TRAJECTORY_PROCESSING_ORDER::COLLISION_CHECK,
                                                                                                                         TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                                         TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::SPLINE_STITCH_CONCATENATE_UP, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                                                     TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                     TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                                     TRAJECTORY_PROCESSING_ORDER::IMPOSE_CONSTANT_TWIST},
                                                                                                                    {
                                                                                                                        TRAJECTORY_PROCESSING_ORDER::LINSPACE,
                                                                                                                        TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                        TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                                    },
                                                                                                                    {TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                                     TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::SPLINE_STITCH_CONCATENATE_UP_COLLISION, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::IMPOSE_CONSTANT_TWIST},
                                                                                                                              {TRAJECTORY_PROCESSING_ORDER::LINSPACE,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY},
                                                                                                                              {TRAJECTORY_PROCESSING_ORDER::COLLISION_CHECK,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::SPLINE_UP_COLLISION, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY},
                                                                                                                              {TRAJECTORY_PROCESSING_ORDER::LINSPACE,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY},
                                                                                                                              {TRAJECTORY_PROCESSING_ORDER::COLLISION_CHECK,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::SPLINE_UP, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::SPLINE,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY},
                                                                                                                              {TRAJECTORY_PROCESSING_ORDER::LINSPACE,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY},
                                                                                                                              {
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                                               TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
                                                                                                                                          
            {PROCESSING_ORDER::STRAIGHT_COLLISION, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::LINSPACE,
                                                                                                           TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                           TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                           TRAJECTORY_PROCESSING_ORDER::COLLISION_CHECK,
                                                                                                           TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                           TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::STRAIGHT, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::LINSPACE,
                                                                                                 TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS,
                                                                                                 TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY,
                                                                                                 TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                 TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})},
            {PROCESSING_ORDER::GRIPPER_ONLY, std::vector<std::vector<TRAJECTORY_PROCESSING_ORDER>>({{TRAJECTORY_PROCESSING_ORDER::GRIPPER,
                                                                                                     TRAJECTORY_PROCESSING_ORDER::RAD_TO_COUNT,
                                                                                                     TRAJECTORY_PROCESSING_ORDER::PREPARE_FOR_PVT}})}};

    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::GripperAction>> m_gripper_client;
    std::mutex m_gripper_client_mutex;

    std::shared_ptr<actionlib::SimpleActionClient<nexus_action_service_definition::BlowAction>> m_blow_client;

    bool m_print_gripper_feedback;

    std::condition_variable m_cv;
    std::atomic<bool> m_monitor_target_thread_boolean;
    std::atomic<bool> m_optional_condition;
    double m_trajectory_end_point_threshold;
    double m_trajectory_spline_point_threshold;

    std::string m_delta_ee_name;

    boost::chrono::high_resolution_clock::time_point m_start_time;
    boost::chrono::high_resolution_clock::time_point m_end_time;

    void waitThread(uint8_t id, std::shared_ptr<bool> timeout);
    void retreiveThread();
    void waitPadTime(double wait_time_thread_pad);
    bool checkThreshold(const Vec3 &to, const double &);
    void monitorTarget(const Vec3 &to);
    void waitGripperTime(const STITCH_INFO& stitch_info, bool trigger_gripper, const double time_gripper_offset, bool open_gripper, const double time_open_gripper_offset_percentage, bool publish_termination_time, bool use_blow, double blow_time, double time_blow_offset, bool final_duration);    

    tf::TransformBroadcaster m_tf_br;

    double m_timeout;

    std::vector<std::shared_ptr<std::thread>> m_wait_threads;
    std::vector<std::shared_ptr<bool>> m_timeout_flags;
    std::atomic_bool m_wait_thread_interrupt;
    std::shared_ptr<std::thread> m_retreive_thread;

    int_map_type m_gear_map;
    bool_map_type m_polarity_map;
    double_map_type m_homing_map;
    kaco::Message m_trigger_msg;
    bool m_collision_ready;
};

#endif
