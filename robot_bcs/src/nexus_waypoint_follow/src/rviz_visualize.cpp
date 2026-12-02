#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/MarkerArray.h>
#include <string>

visualization_msgs::Marker static getMarker(
	int id, double x, double y, float r, float g, float b, std::string &frame)
{
	visualization_msgs::Marker marker;
	marker.header.frame_id = frame;
	marker.id = id;
	marker.header.stamp = ros::Time::now();
	marker.type = marker.SPHERE;
	marker.action = marker.ADD;
	marker.scale.x = 0.25;
	marker.scale.y = 0.25;
	marker.scale.z = 0.25;
	marker.pose.orientation.x = 0;
	marker.pose.orientation.y = 0;
	marker.pose.orientation.z = 0;
	marker.pose.orientation.w = 1.0;
	marker.color.a = 1.0;
	marker.color.r = r / 255.0;
	marker.color.g = g / 255.0;
	marker.color.b = b / 255.0;
	marker.pose.position.x = x;
	marker.pose.position.y = y;
	marker.pose.position.z = 0;
	marker.lifetime.nsec = 0;
	marker.lifetime.sec = 0;

	return marker;
}