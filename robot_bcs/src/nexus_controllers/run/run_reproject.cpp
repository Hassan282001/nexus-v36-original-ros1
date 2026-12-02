#include <ros/ros.h>
#include "trajectory_interface.h"
#include "broadcaster.hpp"
#include "random_utility.hpp"
using namespace nexus_utility;

void setTransform(double x, double y, double z, double roll, double pitch, double yaw, const ros::Time &time, std::string from, std::string to)
{
    tf::Transform t;
    t.setOrigin(tf::Vector3(x, y, z));
    tf::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    t.setRotation(q);
    TFBroadcaster::instance()->addTransform(tf::StampedTransform(t, time, from, to));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    tf::TransformListener listener;
    double elapsed = 0.0;

    ros::Time start = ros::Time::now();
    tf::StampedTransform transform;
    while (elapsed < 5)
    {
        elapsed = ros::Time::now().toSec() - start.toSec();

        listener.waitForTransform(from, to,
                                  ros::Time(0), ros::Duration(3));
        listener.lookupTransform(from, to,
                                 ros::Time(0), transform);

        if ((transform.getOrigin().getX() == x) && (transform.getOrigin().getY() == y) && (transform.getOrigin().getZ() == z) && (transform.getBasis()[0][0] == t.getBasis()[0][0]) && (transform.getBasis()[1][0] == t.getBasis()[1][0]) && (transform.getBasis()[2][0] == t.getBasis()[2][0]) && (transform.getBasis()[0][1] == t.getBasis()[0][1]) && (transform.getBasis()[1][1] == t.getBasis()[1][1]) && (transform.getBasis()[2][1] == t.getBasis()[2][1]) && (transform.getBasis()[0][2] == t.getBasis()[0][2]) && (transform.getBasis()[1][2] == t.getBasis()[1][2]) && (transform.getBasis()[2][2] == t.getBasis()[2][2]))
        {
            break;
        }
    }
}

void getControlPoints(double x1s, double y1s, double z1s, double x2s, double y2s, double z2s, double parabolic_offset, std::vector<Vec3> &control_points)
{
    control_points.clear();
    double diff_z = z2s - z1s;
    double p1;

    if (diff_z > 0)
    {
        p1 = parabolic_offset + diff_z;
        double diff = z1s + p1 + codian_td4_kinematics::Z_tw;
        if (diff > 0)
        {
            p1 = p1 - diff;
        }
    }
    else
    {
        p1 = parabolic_offset;
    }

    control_points.push_back(Vec3(x1s, y1s, z1s));
    control_points.push_back(Vec3(x1s, y1s, z1s + p1));
    control_points.push_back(Vec3(x2s, y2s, z2s + parabolic_offset));
    control_points.push_back(Vec3(x2s, y2s, z2s));
}

Eigen::VectorXd transformPointBodyFrame(const Eigen::MatrixXd &transform, const Eigen::VectorXd &point)
{
    return mr::TransInv(transform) * point;
}

/*
 * Function: Predicts location of landmark in base frame
 * Inputs: landmark_location in homogenous coordinates w.r.t body
 *         lin_vel linear velocity in body frame
 *         ang_vel angular velocity in body frame
 *         dt time to project coordinate forward
 * Returns: landmark_location in homogenous coordinates, projected forward
 */

Eigen::VectorXd getPredictedLocation(const Eigen::VectorXd &landmark_location, const Eigen::VectorXd &lin_vel, const Eigen::VectorXd &ang_vel, const double &dt)
{
    /*Takes the landmarks base pose,
    and robots instantaneous velocity in the body frame (linear and angular)
    and returns the landmarks predicted position in the body frame after delta_t
    */
    if (lin_vel.isZero(0) && ang_vel.isZero(0))
    {
        return landmark_location;
    }

    Eigen::VectorXd body_twist(6);
    body_twist << ang_vel(0) * dt, ang_vel(1) * dt, ang_vel(2) * dt, lin_vel(0) * dt, lin_vel(1) * dt, lin_vel(2) * dt;

    Eigen::MatrixXd V_robot = mr::MatrixExp6(mr::VecTose3(body_twist));

    return transformPointBodyFrame(V_robot, landmark_location);
}
void transformStaticPoint(const double &x, const double &y, const double &z, const std::string &from, const std::string &to, geometry_msgs::PointStamped &point_out, const tf::TransformListener &listener)
{

    geometry_msgs::PointStamped point_in;
    point_in.header.frame_id = from;
    point_in.header.stamp = ros::Time(0);
    point_in.point.x = x;
    point_in.point.y = y;
    point_in.point.z = z;
    listener.transformPoint(to, point_in, point_out);
}

void projectTime(const double &x, const double &y, const double &z, double &x_out, double &y_out, double &z_out, const double &constant_time, Eigen::VectorXd lin_vel, Eigen::VectorXd ang_vel, const tf::TransformListener &listener)
{

    double dt = 0;
    dt += constant_time;

    /*
    We transform it to base frame, project it with velocity of base frame
    Project it back to delta frame
    */
    geometry_msgs::PointStamped b_point;
    std::string from = "mid_delta_base_frame";
    std::string to = "base_footprint";

    transformStaticPoint(x, y, z, from, to, b_point, listener);

    Eigen::VectorXd landmark_location(4);
    landmark_location << b_point.point.x, b_point.point.y, b_point.point.z, 1;

    Eigen::VectorXd predicted = getPredictedLocation(landmark_location, lin_vel, ang_vel, dt);

    geometry_msgs::PointStamped d_point;
    from = "base_footprint";
    to = "mid_delta_base_frame";

    transformStaticPoint(predicted(0), predicted(1), predicted(2), from, to, d_point, listener);

    x_out = d_point.point.x;
    y_out = d_point.point.y;
    z_out = d_point.point.z;
}

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "asd");

    tf::TransformListener m_listener;

    ros::AsyncSpinner spinner(0);
    spinner.start();

    tf::Transform t;
    tf::Quaternion q(0.00498663017267746, -0.006560621587956342, 0.9999659540712053, -0.00042715613670337945);
    t.setRotation(q);

    double roll, pitch, yaw;
    t.getBasis().getRPY(roll, pitch, yaw);

    ros::Time time = ros::Time::now();
    setTransform(-0.656395122721229, -0.012088932821046172, 1.1594486610878467, roll, pitch, yaw, time, "base_footprint", "mid_delta_base_frame");

    double x = -0.1; 
    double y = 0.0; 
    double z = -0.7;
    double x_out, y_out, z_out;
    double constant_time = 0.4;

    Eigen::VectorXd lin_vel(3);
    lin_vel << 0.1, 0, 0;
    Eigen::VectorXd ang_vel(3);
    ang_vel << 0, 0, 0;

    projectTime(x, y, z, x_out, y_out, z_out, constant_time, lin_vel, ang_vel, m_listener);

    std::cout << x_out << '\n';
    std::cout << y_out << '\n';
    std::cout << z_out << '\n';
    
    /*
    std::unique_ptr<nexus_trajectory::TrajectoryInterface> m_trajectory_interface;
    m_trajectory_interface = std::make_unique<nexus_trajectory::TrajectoryInterface>("mid_delta_base_frame");

    std::vector<double> max_velocity = {5.0, 5.0, 5.0};
    std::vector<double> max_acceleration = {30.0, 30.0, 30.0};
    int resolution_pull = 15;
    double constant_time = 0;

    m_trajectory_interface->setParameterizeConfig(max_velocity, max_acceleration, resolution_pull);
    std::vector<TRAJECTORY_PROCESSING_ORDER> processing_order = {TRAJECTORY_PROCESSING_ORDER::SPLINE, TRAJECTORY_PROCESSING_ORDER::INVERSE_KINEMATICS, TRAJECTORY_PROCESSING_ORDER::OPTIMAL_TRAJECTORY};

    for (size_t i = 0; i < 1000; i++)
    {
        std::vector<Vec3> control_points;
        double x1s = fRand(-0.2, 0.2);
        double y1s = fRand(-0.2, 0.2);
        double z1s = fRand(-0.7, -0.85);

        double x2s = fRand(-0.2, 0.2);
        double y2s = fRand(-0.2, 0.2);
        double z2s = fRand(-0.7, -0.85);
        double parabolic_offset = 0.075;

        getControlPoints(x1s, y1s, z1s, x2s, y2s, z2s, parabolic_offset, control_points);

        m_trajectory_interface->setSplineConfig(control_points, resolution_pull);

        uint8_t abort_condition;
        nexus_types::Trajectory trajectory;
        bool ret = m_trajectory_interface->get_trajectory(trajectory, Vec3(), Vec3(), abort_condition, processing_order);
        if (!ret)
            continue;

        double duration = trajectory.getTotalDuration();

        Eigen::VectorXd lin_vel(3);
        lin_vel << fRand(0.03, 0.12), fRand(-0.03, 0.03), fRand(-0.03, 0.03);
        Eigen::VectorXd ang_vel(3);
        ang_vel << fRand(-0.03, 0.03), fRand(-0.03, 0.03), fRand(-0.03, 0.03);

        double x_out, y_out, z_out;
        double padding_time = 0.07;
        projectTime(x2s, y2s, z2s, x_out, y_out, z_out, duration, lin_vel, ang_vel, m_listener, padding_time);

        getControlPoints(x1s, y1s, z1s, x_out, y_out, z_out, parabolic_offset, control_points);
        m_trajectory_interface->setSplineConfig(control_points, resolution_pull);

        trajectory.clear();
        bool ret2 = m_trajectory_interface->get_trajectory(trajectory, Vec3(), Vec3(), abort_condition, processing_order);
        if (!ret2)
            continue;

        double aduration = trajectory.getTotalDuration();

        std::cout << "original duration " << duration << '\n';
        std::cout << "actual duration " << aduration << '\n';
        std::cout << "difference " << fabs(aduration - duration) << '\n';
        std::cout << "percentage " << fabs(aduration - duration) * 100 / duration << '\n';
        std::cout << '\n'
                  << '\n';

        if (!ros::ok())
            return 0;
    }
    */
}