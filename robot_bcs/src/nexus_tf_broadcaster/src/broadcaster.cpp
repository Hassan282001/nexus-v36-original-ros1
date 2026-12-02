#include "broadcaster.hpp"

TFBroadcaster *TFBroadcaster::s_instance = 0;

void TFBroadcaster::addTransform(const tf::StampedTransform &t)
{
    std::lock_guard<std::mutex> scope_lock(t_mutex);

    removeTransform(t);

    transforms.push_back(t);

    if (br == nullptr)
    {
        br = std::make_shared<tf::TransformBroadcaster>();
        m_t_boolean = true;
        m_publisher_thread = std::thread(&TFBroadcaster::publishTransforms, this);
    }
}

void TFBroadcaster::removeTransform(const tf::StampedTransform &t)
{
    std::vector<tf::StampedTransform>::iterator it = transforms.begin();

    while (it != transforms.end())
    {
        if (it->child_frame_id_ == t.child_frame_id_)
        {
            it = transforms.erase(it);
        }
        else
        {
            ++it;
        }
    }
}
TFBroadcaster::~TFBroadcaster()
{
    m_t_boolean = false;
    m_publisher_thread.join();
}

void TFBroadcaster::publishTransforms()
{

    assert(br != nullptr);

    ros::Rate r(10);

    while (ros::ok())
    {
        if (!m_t_boolean)
            return;

        {
            std::lock_guard<std::mutex> scope_lock(t_mutex);

            for (auto i : transforms)
            {
                i.stamp_ = ros::Time::now();
                br->sendTransform(i);
            }
        }
        r.sleep();
    }
}