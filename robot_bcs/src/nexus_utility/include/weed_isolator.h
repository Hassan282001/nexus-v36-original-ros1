#ifndef WEED_ISOLATOR_H_
#define WEED_ISOLATOR_H_
#include <nanoflann.hpp>
#include "ros/ros.h"
#include <nexus_msgs/objectPoint.h>
#include <nexus_msgs/objectPoints.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>

using namespace nanoflann;

struct Point3D
{
    double x, y, z;
};

struct PointCloud
{

    std::vector<Point3D> pts;

    // Must return the number of data points
    inline size_t kdtree_get_point_count() const { return pts.size(); }

    // Returns the dim'th component of the idx'th point in the class:
    // Since this is inlined and the "dim" argument is typically an immediate value, the
    //  "if/else's" are actually solved at compile time.
    inline double kdtree_get_pt(const size_t idx, int dim) const
    {
        if (dim == 0)
            return pts[idx].x;
        else if (dim == 1)
            return pts[idx].y;
    }

    // Optional bounding-box computation: return false to default to a standard bbox computation loop.
    //   Return true if the BBOX was already computed by the class and returned in "bb" so it can be avoided to redo it again.
    //   Look at bb.size() to find out the expected dimensionality (e.g. 2 or 3 for point clouds)
    template <class BBOX>
    bool kdtree_get_bbox(BBOX & /* bb */) const { return false; }

    void remove_point(const size_t idx)
    {

        pts.erase(pts.begin() + idx);
    }
};

// construct a kd-tree index:
typedef KDTreeSingleIndexAdaptor<
    L2_Adaptor<double, PointCloud>,
    PointCloud,
    2 /* dim */
    >
    my_kd_tree_t;

class WeedIsolator
{

public:
    WeedIsolator(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    ~WeedIsolator();
    void filterNeighbors(nexus_msgs::objectPoints &weed_measurements, nexus_msgs::objectPoints &crop_measurements);

    double m_radius;

private:
    void weedCropCb(const nexus_msgs::objectPoints::ConstPtr &weed_msg, const nexus_msgs::objectPoints::ConstPtr &crop_msg);

    typedef message_filters::sync_policies::ExactTime<nexus_msgs::objectPoints, nexus_msgs::objectPoints> m_exact_policy;
    message_filters::Synchronizer<m_exact_policy> *m_exact_synchronizer;

    message_filters::Subscriber<nexus_msgs::objectPoints> m_weed_sub;
    message_filters::Subscriber<nexus_msgs::objectPoints> m_crop_sub;

    ros::Publisher m_weed_pub;
    ros::Publisher m_crop_pub;

    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;
};

#endif
