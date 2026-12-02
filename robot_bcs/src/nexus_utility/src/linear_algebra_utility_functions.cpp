#include "linear_algebra_utility_functions.h"
#include "algebra_helper.hpp"

namespace nexus_utility
{

    double point_line_distance(const Vec3& pt, const Vec3& b0, const Vec3& b1)
    {

        Vec3 b0_b1 = b1 - b0;
        Vec3 b0_pt = pt - b0;
        
        double t = b0_pt.dot(b0_b1) / b0_b1.dot(b0_b1);

        if (t < 0.0) {
            return b0_pt.norm();
        }
        if (t > 1.0) {
            Vec3 diff = pt - b1;
            return diff.norm();
        }
        
        Vec3 projection = b0 + (b0_b1 * t);
        return (pt - projection).norm();

    }

    double point_point_distance(const Vec3 &a0v, const Vec3 &b0v)
    {
        Vec3 diff = a0v - b0v;
        return diff.norm();
    }

    
}