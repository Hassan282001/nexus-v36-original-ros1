#include "controller.h"

void Controller::deleteVisualization()
{
    visualization_msgs::MarkerArray ma;
    visualization_msgs::Marker line_strip;
    line_strip.header.frame_id = m_delta_frame_name;
    line_strip.header.stamp = ros::Time::now();
    line_strip.id = 0;
    line_strip.type = visualization_msgs::Marker::ARROW;
    line_strip.action = visualization_msgs::Marker::DELETEALL;
    m_target_viz_pub.publish(ma);
}

void Controller::sendVisualization(const tf::Vector3 &target, const std_msgs::ColorRGBA &color, const double &lifetime)
{

    geometry_msgs::Point pointRobotPose;

    pointRobotPose.x = 0;
    pointRobotPose.y = 0;
    pointRobotPose.z = 0;

    // visualization of the data association
    visualization_msgs::MarkerArray ma;
    visualization_msgs::Marker line_strip;

    line_strip.header.frame_id = m_delta_frame_name;
    line_strip.header.stamp = ros::Time::now();

    line_strip.id = 0;
    line_strip.type = visualization_msgs::Marker::ARROW;
    line_strip.action = visualization_msgs::Marker::ADD;

    line_strip.lifetime = ros::Duration(lifetime);
    line_strip.pose.position.x = 0;
    line_strip.pose.position.y = 0;
    line_strip.pose.position.z = 0;
    line_strip.pose.orientation.x = 0.0;
    line_strip.pose.orientation.y = 0.0;
    line_strip.pose.orientation.z = 0.0;
    line_strip.pose.orientation.w = 1.0;
    line_strip.scale.x = 0.002; // line uses only x component
    line_strip.scale.y = 0.002;
    line_strip.scale.z = 0.002;
    line_strip.color = color;

    line_strip.points.clear();
    line_strip.points.push_back(pointRobotPose);
    geometry_msgs::Point pointLm;
    pointLm.x = target.getX();
    pointLm.y = target.getY();
    pointLm.z = target.getZ();
    line_strip.points.push_back(pointLm);
    ma.markers.push_back(line_strip);

    m_target_viz_pub.publish(ma);
}
