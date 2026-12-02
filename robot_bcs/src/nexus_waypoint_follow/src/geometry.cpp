#include "geometry.h"
#include <boost/math/constants/constants.hpp>

const double Geometry::dist_to_segment(const std::pair<double, double> &p1,
                                       const std::pair<double, double> &p2,
                                       const std::pair<double, double> &p3)
{
    // segment is from p1 to p2, and we want dist from segment to p3
    double px = p2.first - p1.first;
    double py = p2.second - p1.second;

    double norm = px * px + py * py;

    double u = ((p3.first - p1.first) * px + (p3.second - p1.second) * py) / norm;

    // u = (u >= 1) ? 1 : 0;
    if (u > 1)
    {
        u = 1;
    }
    if (u < 0)
    {
        u = 0;
    }

    double x = p1.first + u * px;
    double y = p1.second + u * py;

    double dx = x - p3.first;
    double dy = y - p3.second;

    double dist = std::pow((dx * dx + dy * dy), 0.5f);

    return dist;
}

const double Geometry::get_angle(const std::pair<double, double> p1,
                                 const std::pair<double, double> p2,
                                 const double yaw)
{
    // needs to be verified with data (not sure if - yaw is needed)
    double angle = std::atan2(p2.second - p1.second, p2.first - p1.first) - yaw;
    return normalizeAngle(angle);
}

const double Geometry::normalizeAngle(double phi)
{
    const double pi = boost::math::constants::pi<double>();

    while (phi > pi)
    {
        phi -= 2 * pi;
    }
    while (phi < -pi)
    {
        phi += 2 * pi;
    }
    return phi;
}

const double Geometry::compute_distance(const std::pair<double, double> p1,
                                        const std::pair<double, double> p2)
{
    return std::pow(std::pow(p1.first - p2.first, 2.0f) + std::pow(p1.second - p2.second, 2.0f), 0.5f);
}

static void extend_line_segment(std::vector<std::pair<double, double>> &segment, double length, std::pair<double, double> &out)
{
    double d = Geometry::compute_distance(segment[0], segment[1]);
    std::pair<double, double> pt1 = segment[0];
    std::pair<double, double> pt2 = segment[1];

    out.first = pt2.first + ((pt2.first - pt1.first) / d) * length;
    out.second = pt2.second + ((pt2.second - pt1.second) / d) * length;
}

static void rotation_vector_by_angle(std::pair<double, double> &point, double angle, std::pair<double, double> &out)
{
    std::vector<double> R;
    R.push_back(std::cos(angle));
    R.push_back(-1 * std::sin(angle));
    R.push_back(std::sin(angle));
    R.push_back(std::cos(angle));

    out.first = R[0] * point.first + R[1] * point.second;
    out.second = R[2] * point.first + R[3] * point.second;
}

static double deg2rad(double angle)
{
    const double PI = boost::math::constants::pi<double>();
    return angle * PI / 180.0;
}

static bool in_square(std::pair<double, double> p, std::vector<std::pair<double, double>> &corners)
{
    int hit_count = 0;

    for (int i = 0; i < corners.size(); i++)
    {
        int i2 = i == corners.size() - 1 ? 0 : i + 1;

        // dont compute any impossible hit
        if ((corners[i].second > p.second && corners[i2].second > p.second) || (corners[i].first > p.first && corners[i2].first > p.first) || (corners[i].first < p.first && corners[i2].first < p.first))
        {
            continue;
        }

        if (corners[i].first == corners[i2].first)
        {
            /*
            A-------B
            |
            P
            |
            C-------D

            if A, P and C are on the same line, all with an x equal
            we shoudnt record the hit, since we are going to record
            the hit on CD

            */
            continue;
        }

        if (corners[i].first < corners[i2].first)
        {
            double a = (corners[i2].second - corners[i].second) / (corners[i2].first - corners[i].first);
            double b = corners[i].second - a * corners[i].first;

            double res = a * p.first + b;

            if (((res >= corners[i].second && res < corners[i2].second) ||
                 (res <= corners[i].second && res > corners[i2].second)) &&
                res < p.second)
            {
                hit_count++;
            }
        }
        else
        {
            double a = (corners[i].second - corners[i2].second) / (corners[i].first - corners[i2].first);
            double b = a == 0 ? corners[i2].second : corners[i].second - a * corners[i].first;

            double res = a * p.first + b;
            if (((res >= corners[i].second && res < corners[i2].second) ||
                 (res <= corners[i].second && res > corners[i2].second)) &&
                res <= p.second)
            {
                hit_count++;
            }
        }
    }
    return hit_count % 2;
}
