#ifndef TRAJACTORY_INTERFACE__H_
#define TRAJACTORY_INTERFACE__H_

#include "ros/ros.h"
#include "trajectory.h"
#include "splines.h"
#include <eigen3/Eigen/Dense>
#include "linspace.h"
#include <tf/transform_listener.h>
#include <fstream>
#include "vec_types/vec.h"
#include "optimal_trajectory.h"
#include "kinematics.hpp"
#include "modern_robotics/modern_robotics.h"
#include "enDat21_encoder.h"
#include <forward_list>
#include <functional>
#include <assert.h>
#include <unordered_map>
#include "codian_manager.h"
#include <optional>
#include <ros/ros.h>
#include <thread>
#include <chrono>
#include <std_msgs/Float64.h>
#include "collision_avoidance.h"
#include <mutex>
#include <optional>
#include "abort_conditions.h"
#include "processing_order.h"

using namespace nexus_types;

namespace nexus_trajectory
{
    void getP1P2(const Vec3 &from, const Vec3 &to, const double &offset, double &p1, double &p2);
    void getRegularSpline(std::vector<Vec3> &control_points, const Vec3 &from, const Vec3 &to);
    void getRegularParabolic(std::vector<Vec3> &control_points, const Vec3 &from, const Vec3 &to, double offset);

    enum E_P2P_METHOD
    {
        CUBIC,
        QUINTIC
    };

    template <typename T>
    struct SplineConfig
    {
        std::vector<T> m_control_points;
        int m_resolution;

        SplineConfig(const std::vector<T> &control_points, int resolution) : m_control_points(control_points), m_resolution(resolution)
        {
        }

        const std::vector<T> &getControlPoints() { return m_control_points; }
        const int getResolution() { return m_resolution; }
    };

    class CollisionCheckConfig
    {
        size_t m_index;
        bool m_try_more = false;
        bool m_just_update = false;

    public:
        explicit CollisionCheckConfig()
        {
        }

        explicit CollisionCheckConfig(const size_t index)
        {
            m_index = index;
        }

        void setJustUpdate(bool v)
        {
            m_just_update = v;
        }

        size_t getIndex()
        {
            return m_index;
        }

        bool isJustUpdate()
        {
            return m_just_update;
        }
    };

    struct PointToPointConfig
    {

        int m_resolution;
        E_P2P_METHOD m_method;
        double m_amax;
        bool m_cartesian;

        PointToPointConfig()
        {

            m_resolution = 50;
            m_method = E_P2P_METHOD::CUBIC;
            m_amax = 10.0;
        }

        PointToPointConfig(int resolution, E_P2P_METHOD method, double amax, bool cartesian) : m_resolution(resolution), m_method(method), m_amax(amax), m_cartesian(cartesian)
        {
        }

        int getResolution()
        {
            return m_resolution;
        }

        E_P2P_METHOD getP2PMethod()
        {
            return m_method;
        }

        double getMaxAcceleration()
        {
            return m_amax;
        }
    };

    class ParameterizeConfig
    {
        std::vector<double> m_max_velocity;
        std::vector<double> m_max_acceleration;

        int m_sample_resolution;

    public:
        ParameterizeConfig(const std::vector<double> &max_velocity, const std::vector<double> &max_acceleration, const int sample_resolution = 15, const std::vector<double> &start_velocity = std::vector<double>())
        {

            for (auto &v : max_velocity)
            {
                if (v <= 0)
                    throw std::runtime_error("max velocity must be greater than 0");
            }
            for (auto &a : max_acceleration)
            {
                if (a <= 0)
                    throw std::runtime_error("max acceleration must be greater than 0");
            }

            assert(max_acceleration.size() == max_velocity.size());

            m_max_velocity = max_velocity;
            m_max_acceleration = max_acceleration;
            m_sample_resolution = sample_resolution;
        }

        void setResolution(const int &resolution)
        {
            m_sample_resolution = resolution;
        }

        std::vector<double> &getMaxVelocity() { return m_max_velocity; }
        std::vector<double> &getMaxAcceleration() { return m_max_acceleration; }
        const int getSampleResolution() { return m_sample_resolution; }
    };

    class LineSpaceConfig
    {
        uint16_t m_resolution;

    public:
        LineSpaceConfig()
        {
            m_resolution = 30;
        }
        explicit LineSpaceConfig(const uint16_t &resolution)
        {
            m_resolution = resolution;
        }

        uint16_t getResolution()
        {
            return m_resolution;
        }
    };

    class TwistGripperConfig
    {
        Eigen::VectorXd m_current_twist;
        double mt;
        int m_resolution;
        double m_acc_time;

    public:
        TwistGripperConfig(const Eigen::VectorXd &current_twist, const double &t, const int resolution, const double &acc_time)
        {
            m_current_twist = current_twist;
            mt = t;
            m_resolution = resolution;
            m_acc_time = acc_time;
        }

        const Eigen::VectorXd &getCurrentTwist()
        {
            return m_current_twist;
        }

        const int getResolution()
        {
            return m_resolution;
        }

        const double &getTime()
        {
            return mt;
        }

        const double &getAccTime()
        {
            return m_acc_time;
        }
    };

    class GripperConfig
    {
    private:
        std::optional<double> m_max_acceleration;
        int m_resolution = 15;

    public:
        GripperConfig() {}
        void setMaxAcceleration(const double &max_acceleration)
        {
            m_max_acceleration = std::make_optional(max_acceleration);
        }

        void setResolution(const int resolution)
        {
            m_resolution = resolution;
        }

        const double &getAcceleration()
        {
            assert(m_max_acceleration.has_value());
            return m_max_acceleration.value();
        }

        const int getResolution()
        {
            return m_resolution;
        }
    };

    class TwistExtensionConfig
    {
        double mt;
        double mt_acc;
        int m_resolution;
        double mt_stop;
        int m_stop_resolution;

    public:
        TwistExtensionConfig(const double &t, const double &t_acc, const int resolution, const double &stop_t, const int stop_resolution)
        {
            mt = t;
            mt_acc = t_acc;
            m_resolution = resolution;
            mt_stop = stop_t;
            m_stop_resolution = stop_resolution;
        }

        const int getResolution()
        {
            return m_resolution;
        }
        const int getStopResolution()
        {
            return m_stop_resolution;
        }
        const double &getTime()
        {
            return mt;
        }
        const double &getAccTime()
        {
            return mt_acc;
        }
        const double &getStopTime()
        {
            return mt_stop;
        }
    };

    class TrajectoryInterface
    {

    public:
        TrajectoryInterface(const std::string &);
        ~TrajectoryInterface();

        bool get_trajectory(Trajectory &trajectory, const Vec3 &start, const Vec3 &end, uint8_t &abort_condition, const std::vector<TRAJECTORY_PROCESSING_ORDER> &processing_order);

        bool stitch_trajectories(Trajectory &A, Trajectory &B);

        void setCollisionChecker(std::shared_ptr<CollisionCheck> collision_checker)
        {
            m_collision_checker = collision_checker;
        }

        void setCollisionCheckConfig(uint8_t index)
        {
            m_collision_config = CollisionCheckConfig(index);
        }

        void setCollisionJustUpdate(bool v)
        {
            m_collision_config.setJustUpdate(v);
        }

        CollisionCheckConfig *getCollisionCheckConfig()
        {
            return &m_collision_config;
        }

        void setCollisionMutex(std::shared_ptr<std::mutex> mtx)
        {
            m_mutex = mtx;
        }

        void setParameterizeConfig(const std::vector<double> &max_velocity, const std::vector<double> &max_acceleration, const int sample_resolution = 15)
        {
            param_config_ = std::make_shared<ParameterizeConfig>(max_velocity, max_acceleration, sample_resolution);
        }

        void setParameterizeResolution(const int resolution)
        {
            assert(param_config_ != nullptr);
            param_config_->setResolution(resolution);
        }

        Eigen::VectorXd getDeltaTwist(const Eigen::VectorXd &base_twist, bool invert);

        std::shared_ptr<ParameterizeConfig> getParameterizeConfig()
        {
            return param_config_;
        }

        void setConverterMap(const std::unordered_map<uint8_t, std::shared_ptr<EnDat21_EncoderValue>> &converters)
        {
            m_converter_map = converters;
        }

        void setLineSpaceConfig(const uint16_t &resolution)
        {

            linspace_config_ = LineSpaceConfig(resolution);
        }
        void setPointToPointConfig(const uint16_t &resolution, const E_P2P_METHOD &method, const double &amax, bool cartesian)
        {
            point_to_point_config_ = std::make_shared<PointToPointConfig>(resolution, method, amax, cartesian);
        }
        std::shared_ptr<PointToPointConfig> getPointToPointConfig()
        {

            return point_to_point_config_;
        }

        void setSplineConfig(const std::vector<Vec3> &control_points, const int resolution)
        {
            m_spline_config = std::make_shared<SplineConfig<Vec3>>(control_points, resolution);
        }

        void setDebugFolderName(const std::string &name)
        {
            p_debug_folder_name = name;
        }

        void setDebugFileName(const std::string &name)
        {
            p_debug_file_name = name;
        }

        size_t getTrajectorySize(const nexus_types::Trajectory &trajectory)
        {
            if (trajectory.j_positions.size())
                return trajectory.j_positions.size();
            else if (trajectory.g_positions.size())
                return trajectory.g_positions.size();
            else
                return 0;
        }

        size_t assertValidIndex(const nexus_types::Trajectory &trajectory, size_t idx)
        {
            if (trajectory.j_positions.size())
            {
                assert(trajectory.j_positions.size() > idx);
                assert(trajectory.j_velocities.size() > idx);
            }
            else
            {
                assert(trajectory.g_positions.size() > idx);
                assert(trajectory.g_velocities.size() > idx);
            }
            assert(trajectory.times.size() > idx);
        }

        void accessTrajectory(nexus_types::Trajectory &trajectory, const size_t idx, const size_t jx, double **pvt)
        {

            if (jx == 3)
            {

                *pvt = &trajectory.g_positions[idx];
                *(pvt + 1) = &trajectory.g_velocities[idx];
                *(pvt + 2) = &trajectory.times[idx];
            }
            else
            {
                *pvt = &trajectory.j_positions[idx][jx];
                *(pvt + 1) = &trajectory.j_velocities[idx][jx];
                *(pvt + 2) = &trajectory.times[idx];
            }
        }

        void write_to_file(const nexus_types::Trajectory &);
        std::string getFileName();

        void setExhaustiveDebug(const bool d)
        {
            exhaustive_debug = d;
        }

        void setTimeDebug(const bool b)
        {
            time_debug = b;
        }

        void setIncludeGripper(const bool d)
        {
            m_include_gripper = d;
        }

        void setGripperPositions(const double &current_angle, const double &target_angle)
        {
            m_current_gripper_pos = current_angle;
            m_target_gripper_pos = target_angle;
        }

        void setGripperPaddingValue(const double &p)
        {
            if ((p < 0.5) || (p > 1.0))
            {
                ROS_ERROR("p must be between 0.5 and 1.0, setting to 0.75");
                m_gripper_pad = 0.75;
                return;
            }
            m_gripper_pad = p;
        }

        void setGripperConfig(const double &max_acceleration, const int resolution = 15)
        {
            gripper_config.setMaxAcceleration(max_acceleration);
            gripper_config.setResolution(resolution);
        }

        void setTwistGripperConfig(const Eigen::VectorXd &twist, const double &t, const int resolution, const double &acc_time)
        {
            assert(m_transform_initialized);
            m_twist_gripper_config = std::make_shared<TwistGripperConfig>(twist, t, resolution, acc_time);
        }

        bool preparteBaseDeltaTransformation()
        {

            try
            {
                m_listener.waitForTransform("base_footprint", m_delta_frame_name,
                                            ros::Time(0), ros::Duration(30));
            }
            catch (tf::TransformException ex)
            {
                ROS_ERROR("%s", ex.what());
                return false;
            }

            ROS_DEBUG_STREAM("Found Delta Base Transform for " << m_delta_frame_name.c_str());

            tf::StampedTransform transform;

            try
            {
                m_listener.lookupTransform("base_footprint", m_delta_frame_name,
                                           ros::Time(0), transform);
            }
            catch (tf::TransformException ex)
            {
                ROS_ERROR("%s", ex.what());
                return false;
            }

            Eigen::Vector3d translation;
            translation << transform.getOrigin().getX(), transform.getOrigin().getY(), transform.getOrigin().getZ();
            double roll, pitch, yaw;
            transform.getBasis().getRPY(roll, pitch, yaw);
            Eigen::Vector3d rotation;
            rotation << roll, pitch, yaw;

            m_base_to_delta_transformation = mr::getTransformation(translation, rotation);
            m_base_to_delta_transformation_inverse_adjoint = mr::Adjoint(mr::TransInv(m_base_to_delta_transformation));

            m_transform_initialized = true;
            return true;
        }

        void checkWorkingArea(bool a)
        {
            m_check_wa = a;
        }

        std::string p_debug_folder_name = "";

        enum PVT_RESULT
        {
            NONE,
            EMPTY,
            UPPER_BOUNDARY
        };

    private:
        std::shared_ptr<std::mutex> m_mutex;

        void example_function(nexus_types::Trajectory &trajectory);
        void linspace_function(nexus_types::Trajectory &trajectory, const Vec3 &start, const Vec3 &end, const int resolution);
        void spline_function(nexus_types::Trajectory &trajectory, const std::vector<Vec3> &control_points, const int resolution);
        bool get_gripper_points(nexus_types::Trajectory &, const double &);
        bool integrate_twist_function(nexus_types::Trajectory &trajectory, const Eigen::VectorXd &twist, const Vec3 &current_delta_gripper_point, const int resolution, const double &time);
        bool inverse_kinematic_function(nexus_types::Trajectory &trajectory, bool, TD4_Codian::INVERSE_KINEMATIC_RESULT& res);
        bool inverse_velocity_kinematic_function(nexus_types::Trajectory &trajectory);
        void rad_to_count_function(nexus_types::Trajectory &trajectory, bool include_gripper);
        bool prepare_for_pvt_function(nexus_types::Trajectory &trajectory, PVT_RESULT &);
        void publish_joints_function(nexus_types::Trajectory &trajectory);
        bool point_to_point_gripper_function(nexus_types::Trajectory &trajectory, const double &thetastart, const double &thetaend, const double &aMax, const E_P2P_METHOD &method, const int index_start, const int index_end);
        bool point_to_point_constant_gripper_function(nexus_types::Trajectory &trajectory, const double &thetastart, const double &thetaend, const double &Tf, const E_P2P_METHOD &method, const int index_start, const int index_end, const double &max_acceleration);
        bool optimal_trajectory_function(Trajectory &trajectory, std::vector<double> &max_velocity, std::vector<double> &max_acceleration, const int resolution);
        bool impose_constant_twist(Trajectory &t, const Eigen::VectorXd &finalCVelocity, const int resolution, const double &time, const double &acc_time);

        bool debug = false;
        bool exhaustive_debug = false;
        bool m_include_gripper = false;
        bool time_debug = false;

        std::string p_debug_file_name = "";

        std::shared_ptr<ParameterizeConfig> param_config_;

        LineSpaceConfig linspace_config_;

        std::string m_delta_frame_name;
        tf::TransformListener m_listener;
        Eigen::MatrixXd m_base_to_delta_transformation;
        Eigen::MatrixXd m_base_to_delta_transformation_inverse_adjoint;

        bool m_transform_initialized = false;

        std::shared_ptr<codian_td4_kinematics::TD4_Codian> td4_codian_;
        std::unordered_map<uint8_t, std::shared_ptr<EnDat21_EncoderValue>> m_converter_map;

        Eigen::VectorXd m_current_twist;
        double m_twist_gripper_time;

        std::shared_ptr<PointToPointConfig> point_to_point_config_;
        bool m_ros_handles_initialized = false;
        ros::NodeHandle m_nh;

        CodianManager m_codian_manager;
        CollisionCheckConfig m_collision_config;

        double m_gripper_pad = 0.75;
        double m_target_gripper_pos, m_current_gripper_pos;

        std::shared_ptr<Spline<Vec3, double>> m_spline_curve;
        std::shared_ptr<SplineConfig<Vec3>> m_spline_config;
        std::shared_ptr<TwistGripperConfig> m_twist_gripper_config;

        std::shared_ptr<CollisionCheck> m_collision_checker;

        GripperConfig gripper_config;
        bool m_check_wa = true;
    };

}
#endif
