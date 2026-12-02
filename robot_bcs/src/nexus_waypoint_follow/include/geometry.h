#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Point32.h>
#include <ros/ros.h>
#include <boost/math/constants/constants.hpp>

class Geometry
{
public:
    static const double dist_to_segment(const std::pair<double, double> &p1,
                                        const std::pair<double, double> &p2,
                                        const std::pair<double, double> &p3);

    static const double get_angle(const std::pair<double, double> p1,
                                  const std::pair<double, double> p2,
                                  const double yaw);

    static const double normalizeAngle(const double phi);

    static const double compute_distance(const std::pair<double, double> p1,
                                         const std::pair<double, double> p2);
};