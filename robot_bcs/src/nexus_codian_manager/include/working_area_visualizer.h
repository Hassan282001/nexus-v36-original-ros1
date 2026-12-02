#ifndef WORKING_AREA_VISUALIZER_H
#define WORKING_AREA_VISUALIZER_H

#include <ros/ros.h>
#include <map>
#include <tf/transform_listener.h>
#include <optional>
#include <atomic>
#include <thread>
#include <geometry_msgs/PolygonStamped.h>
#include <mutex>
#include "codian_manager.h"

class WorkingAreaVisualizer
{
public:
    static WorkingAreaVisualizer *instance()
    {
        if (!s_instance)
            s_instance = new WorkingAreaVisualizer;
        return s_instance;
    }

    bool registerDelta(const std::string &name);
    void initialize(double);
    void publishTransforms();
    void getPolygon(const std::string &name, const tf::StampedTransform &base_to_delta);

private:
    static WorkingAreaVisualizer *s_instance;
    WorkingAreaVisualizer()
    {
    }

    ~WorkingAreaVisualizer();

    double m_publish_rate;

    std::map<std::string, std::unique_ptr<ros::Publisher>> m_publisher_map;
    std::map<std::string, std::unique_ptr<ros::Publisher>> m_publisher_backlimit_map;

    std::map<std::string, geometry_msgs::PolygonStamped> m_polygon_map;
    std::map<std::string, geometry_msgs::PolygonStamped> m_polygon_backlimit_map;

    ros::NodeHandle m_nh;

    std::mutex m_mutex;
    std::thread m_publish_thread;
    bool m_thread_boolean = false;
    tf::TransformListener m_listener;
};

#endif