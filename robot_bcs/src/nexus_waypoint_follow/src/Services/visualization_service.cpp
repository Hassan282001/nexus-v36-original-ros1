#include "Services/visualization_service.hpp"
#include <geometry_msgs/PolygonStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>

VisualizationService::VisualizationService() {}
VisualizationService::VisualizationService(ros::NodeHandle &nh)
{
    nh.getParam("world_frame", _world_frame);
    _segment_pub = nh.advertise<nav_msgs::Path>("tangent", 1, true);
    _map_pub = nh.advertise<nav_msgs::Path>("vizPath", 1, true);
    _zone_pub = nh.advertise<geometry_msgs::PolygonStamped>("polygon", 1, true);
}

void VisualizationService::publish_segment(std::pair<std::pair<double, double>, std::pair<double, double>> segment)
{
    if (segment == _last_segment_published)
    {
        return;
    }
    _last_segment_published = segment;

    nav_msgs::Path msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = _world_frame;
    geometry_msgs::PoseStamped pose;
    pose.pose.position.x = segment.first.first;
    pose.pose.position.y = segment.first.second;
    msg.poses.push_back(pose);
    pose.pose.position.x = segment.second.first;
    pose.pose.position.y = segment.second.second;
    msg.poses.push_back(pose);
    _segment_pub.publish(msg);
}
void VisualizationService::visualize_map(std::vector<std::vector<std::pair<double, double>>> map)
{
    std::vector<geometry_msgs::PoseStamped> points;
    for (int i = 0; i < map.size(); i++)
    {
        for (int j = 0; j < map[i].size(); j++)
        {
            geometry_msgs::PoseStamped pose;
            pose.pose.position.x = map[i][j].first;
            pose.pose.position.y = map[i][j].second;
            points.push_back(pose);
        }
    }
    nav_msgs::Path msg;
    msg.header.frame_id = _world_frame;
    msg.header.stamp = ros::Time::now();
    for (auto &pose : points)
    {
        msg.poses.push_back(pose);
    }
    _map_pub.publish(msg);
}
void VisualizationService::publish_zone(std::vector<std::pair<double, double>> zone)
{
    geometry_msgs::PolygonStamped ps;
    ps.header.stamp = ros::Time::now();

    for (auto &pt : zone)
    {
        geometry_msgs::Point32 p;
        p.x = pt.first;
        p.y = pt.second;
        ps.polygon.points.push_back(p);
    }
    ps.header.frame_id = _world_frame;
    _zone_pub.publish(ps);
}