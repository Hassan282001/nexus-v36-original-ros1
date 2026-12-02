#ifndef BROADCASTER_H
#define BROADCASTER_H

#include <ros/ros.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf/transform_broadcaster.h>
#include <mutex>
#include <thread>

class TFBroadcaster
{
public:
    static TFBroadcaster *instance()
    {
        if (!s_instance)
            s_instance = new TFBroadcaster;
        return s_instance;
    }

    ~TFBroadcaster();

    void addTransform(const tf::StampedTransform &);
    void removeTransform(const tf::StampedTransform &t);

private:
    static TFBroadcaster *s_instance;
    TFBroadcaster()
    {
    }

    void publishTransforms();

    std::vector<tf::StampedTransform> transforms;
    std::mutex t_mutex;

    std::shared_ptr<tf::TransformBroadcaster> br;
    std::atomic_bool m_t_boolean;
    std::thread m_publisher_thread;
};

#endif