#ifndef SLAM_H_
#define SLAM_H_

#include "fastslam_functions.h"
#include "math_functions.h"
#include "matrix_manipulation.h"
#include "jacobian.h"
#include <nanoflann.hpp>
#include "modern_robotics/modern_robotics.h"
#include "association_mrpt_interface.h"
#include <cstdlib>
#include <ctime>
#include <thread>
#include <mutex>
#include <nexus_slam/slam_time_profile.h>
#include <nexus_delta_setter/getDeltaActivity.h>
#include <nexus_delta_setter/getDeltaActivityRequest.h>
#include <nexus_delta_setter/getDeltaActivityResponse.h>

using namespace nanoflann;

typedef KDTreeSingleIndexAdaptor<
    L2_Adaptor<double, struct Landmarks>,
    struct Landmarks,
    3>
    my_kd_tree_t;

typedef KDTreeSingleIndexAdaptor<
    Max_Adaptor<double, struct Landmarks>,
    struct Landmarks,
    3>
    my_kd_max_tree_t;

nav_msgs::Odometry TF_to_odom(const tf::StampedTransform &transform);
void fillCovarianceFromOdometry(Eigen::MatrixXd &variance, const nav_msgs::Odometry &odom_msg);
void fillCovarianceFromOdometry2D(Eigen::MatrixXd &variance, const nav_msgs::Odometry &odom_msg);

static constexpr double M_PI_MUL_2 = 2 * M_PI;

class SLAMBASE
{
public:
    SLAMBASE(ros::NodeHandle &nh, ros::NodeHandle &pnh, bool);
    virtual ~SLAMBASE();

    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;

    bool look_up_odometry(tf::StampedTransform &transform, const ros::Time &stamp, const std::string &frame_from, const std::string &frame_to, double wait_for);

    void get_pose_increment(const nav_msgs::Odometry &last, const nav_msgs::Odometry &current, mrpt::poses::CPose3D &poseIncrement);

    void updateMeasurementCovariance(nexus_msgs::objectPoint &measurement);
    void updateMeasurementCovariances(nexus_msgs::objectPoints &measurements);

    void read_params();
    void pub_odometry(const mrpt::poses::CPose3D &pose, const MatrixXd &pose_covariance);
    void publish_neg_info_camera_area(std::unordered_map<std::string, tf::StampedTransform> &, std::map<std::string, double> &distance_map);
    void publish_kd_camera_area(std::unordered_map<std::string, tf::StampedTransform> &, std::map<std::string, double> &distance_map);
    void publish_kd_radius(VectorXd &);
    void delete_rviz_landmarks();
    void compute_ellipse_orientation_scale(tf::Quaternion &orientation, Eigen::Vector3d &scale, const mrpt::math::CMatrixDouble covariance);
    void update_camera_info(const double &depth);
    bool get_query_point(std::unordered_map<std::string, Eigen::MatrixXd> &current_camera_to_world_transform, std::unordered_map<std::string, tf::StampedTransform> &, const ros::Time &);
    bool get_max_depth(const nexus_msgs::objectPoints &observations, double &max_depth);
    virtual void setup_reconfigure_params() = 0;
    virtual bool initialize() = 0;
    virtual void set_image(const sensor_msgs::Image &img) = 0;
    virtual void run(nexus_msgs::objectPoints &msg, const nav_msgs::Odometry &odom_msg) = 0;

    void cameraInfoCb(const sensor_msgs::CameraInfo &msg);

    std::vector<double> calculateBox(const std::string &, double scale, const double &depth);

    template <typename T, typename F>
    bool query_kd_tree(std::vector<std::pair<size_t, double>> &result_indices_container,
                       const std::unordered_map<std::string, Eigen::MatrixXd> &current_camera_to_world_transform,
                       std::map<std::string, std::vector<double>> &box,
                       T &landmark_structure);

    template <typename T, typename F>
    void landmark_filter_query_kd_tree(std::vector<std::pair<size_t, double>> &,
                                       T &,
                                       VectorXd &);

    bool populateCameraWorldTransforms(
        std::unordered_map<std::string, Eigen::MatrixXd> &current_camera_to_world_transform,
        std::unordered_map<std::string, tf::StampedTransform> &current_world_to_camera_transform,
        const ros::Time &stamp);

    template <typename T>
    void viz_data_association(const std::vector<std::pair<int, int>> &current_association,
                              T &landmark_structure,
                              VectorXd &robot_pose);

    template <typename T>
    void publish_image(const sensor_msgs::Image &image_msg, T &landmark_structure, const std::vector<std::pair<int, int>> &current_association);
    
    template <typename T, typename F>
    void publish_map_and_association_landmarks(T &landmark_structure, VectorXd &robotpose, 
    std::unordered_map<std::string, tf::StampedTransform> &current_world_to_camera_transform,
    const std::vector<std::pair<size_t, double>> &neg_info_indices_dists,
    std::vector<std::pair<int, int>>& current_association);

    bool broadcast_tf(const mrpt::poses::CPose3D &out_mean);

    void body_twist(const Eigen::Matrix4d &T_i_0, const Eigen::Matrix4d &T_i_1, const double &dt, Eigen::Vector3d &lin_vel, Eigen::Vector3d &ang_vel);

    void makeRightHanded(Eigen::Matrix3d &eigenvectors,
                         Eigen::Vector3d &eigenvalues);

    virtual void print_state() = 0;

    bool getBaseCameraTransforms();

    std::string m_reference_frame;
    std::string m_parent_frame;
    std::string m_base_frame;

    tf::TransformListener m_listener;
    tf::TransformBroadcaster m_br;
    nav_msgs::Odometry m_last_transform;

    Eigen::Matrix4d m_last_output_transform;

    std::map<std::string, double> m_distance_map;
    std::map<std::string, sensor_msgs::CameraInfo> m_camera_info_map;
    std::map<std::string, double> m_x_top_mul;
    std::map<std::string, double> m_y_top_mul;
    std::map<std::string, double> m_x_mid_mul;
    std::map<std::string, double> m_y_mid_mul;

    std::map<std::string, std::vector<double>> m_negative_info_box;
    std::map<std::string, std::vector<double>> m_kd_box;

    std::map<std::string, tf::StampedTransform> m_base_to_camera_transform_box;

    std::map<std::string, ros::Publisher> m_negative_information_box_visual_pub;
    std::map<std::string, ros::Publisher> m_kd_box_visual_pub;

    bool m_broadcast_transform;
    bool m_test_mode = false;

    bool m_rviz;
    bool p_debug_time;
    double m_chi2quantile;
    int m_confidence_count;

    bool p_debug_association;
    bool m_allow_known_association_usage;

    image_transport::Publisher image_repub_;

    std::string m_camera_frame;
    std::string m_camera_name;

    ros::ServiceClient m_delta_setter_client;

    Eigen::MatrixXd m_measurement_covariance;

    bool m_modulate_variance_from_measurement;

    std::shared_ptr<image_transport::ImageTransport> it_;

    std::string m_landmark_file_path;
    std::string m_properties_file_path;
    bool m_inflated_visualization;
    bool m_delta_time;
    std::string m_data_association_method;
    bool m_kd_tree;
    bool m_negative_information;
    double m_landmark_filter_radius;

    bool p_first_measurement;
    bool p_first_iteration;

    ros::Publisher m_odom_pub;
    ros::Publisher m_data_association_viz_pub;
    ros::Publisher m_state_viz_pub;

    ros::Publisher m_map_landmark_pub;
    ros::Publisher m_association_landmarks_pub;
    ros::Publisher m_landmark_kd_radius_point_pub;
    ros::Publisher m_outofframe_landmarks_pub;
    
    ros::Time m_stampCurrentUpdate;
    ros::Time m_stampLastUpdate;

    bool p_debug_confidence;
    ros::Publisher m_confidence_count_publisher;
    
    bool m_twod_mode;
    double m_x_noise;
    double m_y_noise;
    double m_z_noise;

    Eigen::MatrixXd m_Q;

    bool m_image_mode;
    ros::Subscriber m_cam_info_sub;

    std::optional<sensor_msgs::CameraInfo> m_camera_info;

    bool m_parallel_for;

    bool m_time_profiling;
    bool m_time_profiling_per_particle;
};

class FastSLAM_BASE : public SLAMBASE
{
public:
    FastSLAM_BASE(ros::NodeHandle &nh, ros::NodeHandle &pnh, bool);
    virtual ~FastSLAM_BASE();
    bool initialize();
    // virtual void run(const nexus_msgs::objectPoints& msg, const nav_msgs::Odometry& odom_msg) = 0;

    void get_params();
    std::vector<std::pair<int, int>> dataassociation(Particle &particle, const nexus_msgs::objectPoints &observations);
    virtual void predict(Particle &particle, const mrpt::poses::CPose3D &pose_increment) = 0;

    int add_feature(Particle &particle, const VectorXd &zf, const MatrixXd &R, int16_t class_name, const double &u, const double &v, bool, const int);
    virtual bool update_particle_position(Particle &particle, const mrpt::poses::CPose3D &pose_increment) = 0;

    void sample_pose_2d(Particle &particle, const mrpt::poses::CPose3D &pose_increment);
    void sample_pose(Particle &particle, const mrpt::poses::CPose3D &pose_increment);

    void setupDdreconfigureParams();

    void update_initialization(const nav_msgs::Odometry &odom);
    void publish_poses();

    // void viz_data_association(Particle& particle) ;
    void publish_landmarks(Particle &particle, const mrpt::poses::CPose3D &averge_pose);

    ros::Publisher m_poses_pub;
    ros::ServiceServer m_service_resetPF;

    void negative_information(Particle &);

    bool resetParticleFilter(nexus_action_service_definition::purge::Request &rqt, nexus_action_service_definition::purge::Response &resp);

    Particle m_particle;

    bool m_publish_poses;
    virtual void setup_reconfigure_params() = 0;
    virtual void print_state() = 0;
    void publish_information();
    void prune_landmarks();
    void remove_thread();
    std::mutex m_prune_mutex;
    std::atomic_bool m_prune_thread_boolean;
    std::thread m_prune_thread;
    bool initialized = false;

    bool p_debug_prediction;
    bool p_debug_initialization;
    bool p_debug_covariance;

    void negativeInformationCb(bool value);
    void chi2QuantileCb(double value);
    void essThresholdCb(double value);

    ros::Publisher m_time_profile_pub;

    double m_last_cov_norm;
    double m_original_covariance_accumulated;
    double m_final_covariance_accumulated;

private:
    double m_ess_threshold;
    bool m_collect_stat;

    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> p_ddr;
};

class FastSLAM1 : public FastSLAM_BASE
{
public:
    FastSLAM1(ros::NodeHandle &nh, ros::NodeHandle &pnh, bool);
    ~FastSLAM1();
    void set_image(const sensor_msgs::Image &img) { image = img; }

    void predict(Particle &particle, const mrpt::poses::CPose3D &pose_increment);
    void run(nexus_msgs::objectPoints &msg, const nav_msgs::Odometry &odom_msg);

    void setup_reconfigure_params();

    void print_state();

    bool update_particle_position(Particle &particle, const mrpt::poses::CPose3D &pose_increment);

    void no_measurement_particle_thread(const mrpt::poses::CPose3D &pose_increment, Particle &particle);
    void particle_thread(const mrpt::poses::CPose3D &pose_increment, Particle &particle, const nexus_msgs::objectPoints &observations);

    sensor_msgs::Image image;
};

#endif
