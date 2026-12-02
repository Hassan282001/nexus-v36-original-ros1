#ifndef KD_CONTROL_H_
#define KD_CONTROL_H_
#include <cstdlib>
#include <iostream>
#include <nanoflann.hpp>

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

// construct a kd-tree index:
typedef KDTreeSingleIndexAdaptor<
    L2_Adaptor<double, PointCloud<double>>,
    PointCloud<double>,
    3 /* dim */
    >
    my_3_kd_tree_t;

#endif