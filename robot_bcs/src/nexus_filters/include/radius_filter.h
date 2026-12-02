#ifndef RADIUS_FILTER_H_
#define RADIUS_FILTER_H_

#include <ros/ros.h>
#include <nanoflann.hpp>
#include <nexus_msgs/objectPoint.h>
#include <nexus_msgs/objectPoints.h>

#include <message_filters/time_synchronizer.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>

#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
using namespace nanoflann;

template <typename T>
struct Point3D
{
    T x, y, z;
};

template <typename T>
struct PointCloud
{

    std::vector<Point3D<T>> pts;

    // Must return the number of data points
    inline size_t kdtree_get_point_count() const { return pts.size(); }

    // Returns the dim'th component of the idx'th point in the class:
    // Since this is inlined and the "dim" argument is typically an immediate value, the
    //  "if/else's" are actually solved at compile time.
    inline T kdtree_get_pt(const size_t idx, int dim) const
    {
        if (dim == 0)
            return pts[idx].x;
        else if (dim == 1)
            return pts[idx].y;
        else
            return pts[idx].z;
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
    L2_Adaptor<double, PointCloud<double>>,
    PointCloud<double>,
    2 /* dim */
    >
    my_2_kd_tree_t;

class RadiusFilter
{
public:
    RadiusFilter(ros::NodeHandle &nh, ros::NodeHandle &pnh);

    void setRadius(double r)
    {
        m_radius = r;
        m_radius_sq = pow(m_radius, 2);
    }

    void filter_nn(const nexus_msgs::objectPoints::ConstPtr &crops, nexus_msgs::objectPoints &weeds);
    void callback(const nexus_msgs::objectPoints::ConstPtr &weeds, const nexus_msgs::objectPoints::ConstPtr &crops);

private:
    void setupDdreconfigureParams();
    void radiusCB(double);
    void filterCloseToCropCB(bool);
    void enableCB(bool);
    ros::NodeHandle &m_nh;
    ros::NodeHandle &m_pnh;
    double m_radius;
    double m_radius_sq;
    bool m_filter_close_to_crop;
    bool m_enabled;
    std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> m_ddr;

    ros::Publisher m_filtered_weed_pub;

    message_filters::Subscriber<nexus_msgs::objectPoints> m_crop_sub;
    message_filters::Subscriber<nexus_msgs::objectPoints> m_weed_sub;

    typedef message_filters::sync_policies::ExactTime<nexus_msgs::objectPoints, nexus_msgs::objectPoints> m_exact_sync_policy;
    std::unique_ptr<message_filters::Synchronizer<m_exact_sync_policy>> m_exact_sync;
};

#endif