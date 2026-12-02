#include "target_projection.hpp"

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

void transformStaticPoint(const double &x, const double &y, const double &z, const std::string &from, const std::string &to, geometry_msgs::PointStamped &point_out, const tf::TransformListener& listener)
{

    geometry_msgs::PointStamped point_in;
    point_in.header.frame_id = from;
    point_in.header.stamp = ros::Time(0);
    point_in.point.x = x;
    point_in.point.y = y;
    point_in.point.z = z;
    listener.transformPoint(to, point_in, point_out);
}

void transformAndProject(double &x_delta, double &y_delta, double &z_delta, 
                         const Eigen::VectorXd &lin_vel, const Eigen::VectorXd &ang_vel, 
                         std::string from, std::string to,
                         const double &dt, const tf::TransformListener& listener)
{
    geometry_msgs::PointStamped b_point;
    transformStaticPoint(x_delta, y_delta, z_delta, from, to, b_point, listener);

    Eigen::VectorXd landmark_location(4);
    landmark_location << b_point.point.x, b_point.point.y, b_point.point.z, 1;

    Eigen::VectorXd predicted = getPredictedLocation(landmark_location, lin_vel, ang_vel, dt);

    geometry_msgs::PointStamped d_point;
    std::string from_temp = from;
    from = to;
    to = from_temp;
    transformStaticPoint(predicted(0), predicted(1), predicted(2), from, to, d_point, listener);

    x_delta = d_point.point.x;
    y_delta = d_point.point.y;
    z_delta = d_point.point.z;
}
