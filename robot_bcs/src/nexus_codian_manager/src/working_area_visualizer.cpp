#include "working_area_visualizer.h"
#include "kinematics_constants.hpp"
#include "kinematics.hpp"

WorkingAreaVisualizer *WorkingAreaVisualizer::s_instance = 0;

bool WorkingAreaVisualizer::registerDelta(const std::string &name)
{
    tf::StampedTransform base_to_delta;

    try
    {
        m_listener.waitForTransform("base_footprint", name, ros::Time(0), ros::Duration(3));
        m_listener.lookupTransform("base_footprint", name, ros::Time(0), base_to_delta);
    }
    catch (tf::TransformException ex)
    {
        ROS_ERROR("%s", ex.what());
        return false;
    }

    {
        std::map<std::string, std::unique_ptr<ros::Publisher>>::const_iterator it = m_publisher_map.find(name);
        if (it != m_publisher_map.end())
            return true;

        std::lock_guard<std::mutex> scope_lock(m_mutex);
        getPolygon(name, base_to_delta);
        std::string topic_name = name + "_working_area";
        std::unique_ptr<ros::Publisher> pub = std::make_unique<ros::Publisher>(m_nh.advertise<geometry_msgs::PolygonStamped>(topic_name, 1));
        m_publisher_map[name] = std::move(pub);
    }

    return true;
}

WorkingAreaVisualizer::~WorkingAreaVisualizer()
{
    m_thread_boolean = false;
    if (m_publish_thread.joinable())
        m_publish_thread.join();
}

void WorkingAreaVisualizer::getPolygon(const std::string &name, const tf::StampedTransform &base_to_delta)
{
    double theta = 0;
    geometry_msgs::PolygonStamped polygon;

    while (theta < M_PI * 2)
    {
        double radius = codian_td4_kinematics::getRadius(theta);
        tf::Vector3 delta_point;
        delta_point.setX(radius * cos(theta));
        delta_point.setY(radius * sin(theta));
        tf::Vector3 base_point = base_to_delta * delta_point;
        geometry_msgs::Point32 pt;
        pt.x = base_point.getX();
        pt.y = base_point.getY();
        pt.z = 0;
        polygon.polygon.points.push_back(pt);
        theta += 0.05;
    }

    polygon.header.frame_id = "base_footprint";
    m_polygon_map[name] = polygon;
}

void WorkingAreaVisualizer::initialize(double publish_rate)
{

    if (m_thread_boolean)
        return;

    m_publish_rate = publish_rate;

    m_publish_thread = std::thread(&WorkingAreaVisualizer::publishTransforms, this);

    m_thread_boolean = true;
}

void WorkingAreaVisualizer::publishTransforms()
{
    ros::Rate r(m_publish_rate);

    while (ros::ok())
    {
        if (!m_thread_boolean)
            return;

        {
            std::lock_guard<std::mutex> scope_lock(m_mutex);

            std::map<std::string, std::unique_ptr<ros::Publisher>>::const_iterator it = m_publisher_map.begin();

            while (it != m_publisher_map.end())
            {
                m_polygon_map[it->first].header.stamp = ros::Time(0);
                it->second->publish(m_polygon_map[it->first]);
                ++it;
            }
        }
        r.sleep();
    }
}
