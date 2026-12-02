#include "codian_manager.h"

using namespace codian_td4_kinematics;

void CodianManager::registerCodian(const std::string &frame_name)
{

    m_delta_frame_name = frame_name;
    double wall_y_coordinate;
    if (!m_nh.hasParam("/codian_wall_map"))
    {
        ROS_WARN("please provide codian_wall_map to parameter server");
        wall_y_coordinate = std::nan("");
    }
    else
    {
        std::map<std::string, double> codian_wall_map;
        m_nh.getParam("/codian_wall_map", codian_wall_map);

        std::map<std::string, double>::const_iterator it = codian_wall_map.find(frame_name);
        if (it == codian_wall_map.end())
        {
            wall_y_coordinate = std::nan("");
        }
        else
        {

            m_base_wall_coordinate = codian_wall_map[frame_name];
            std::vector<std::pair<double, double>> wall_points;

            if (!getWallPoints(m_base_wall_coordinate, m_delta_wall_coordinate))
            {
                ROS_ERROR("Failed to getWallPoints Codian %s", frame_name.c_str());
            }

            double shrunk_base_wall_coordinate;
            if (m_base_wall_coordinate < 0)
            {
                shrunk_base_wall_coordinate = m_base_wall_coordinate + 0.01;
            }
            else
            {
                shrunk_base_wall_coordinate = m_base_wall_coordinate - 0.01;
            }

            if (!getWallPoints(shrunk_base_wall_coordinate, m_delta_wall_shrunk_coordinate))
            {
                ROS_ERROR("Failed to getWallPoints Codian %s", frame_name.c_str());
            }
        }
    }

    m_codian = std::make_shared<TD4_Codian>(m_delta_wall_coordinate, m_delta_wall_shrunk_coordinate, m_debug);

    getRotationMatrix("base_footprint", m_delta_frame_name, m_rotation_only); // delta to base rotation
    getFullMatrix("base_footprint", m_delta_frame_name, m_full_transform);    // base to delta
    m_full_transform_inverse = m_full_transform.inverse();

    tf::Vector3 b;
    b.setX(0);
    b.setY(1);
    b.setZ(0);
    getSideVector(b, m_left_side_vector);

    b.setX(0);
    b.setY(-1);
    b.setZ(0);
    getSideVector(b, m_right_side_vector);

    m_left_side_vector += m_full_transform.getOrigin();
    m_right_side_vector += m_full_transform.getOrigin();

    if (!std::isnan(m_base_wall_coordinate))
    {

        if (m_base_wall_coordinate > 0)
        {
            if (m_left_side_vector.getY() > m_base_wall_coordinate)
            {
                m_left_side_vector.setY(m_base_wall_coordinate);
            }
        }
        else
        {
            if (m_right_side_vector.getY() < m_base_wall_coordinate)
            {
                m_right_side_vector.setY(m_base_wall_coordinate);
            }
        }
    }

    double x_center_delta_c1 = 0;
    double y_center_delta_c1 = 0;
    
    double x_center_delta_c2 = -cL_to_cR;
    double y_center_delta_c2 = 0;

    tf::Point point_delta_c1(x_center_delta_c1, y_center_delta_c1, 0.0);
    tf::Point point_base_footprint_c1 = m_full_transform * point_delta_c1;

    m_x_center_base_c1 = point_base_footprint_c1.getX();
    m_y_center_base_c1 = point_base_footprint_c1.getY();

    tf::Point point_delta_c2(x_center_delta_c2, y_center_delta_c2, 0.0);
    tf::Point point_base_footprint_c2 = m_full_transform * point_delta_c2;

    m_x_center_base_c2 = point_base_footprint_c2.getX();
    m_y_center_base_c2 = point_base_footprint_c2.getY();
    
}

void CodianManager::getSideVector(const tf::Vector3 &b, tf::Vector3 &side_vector)
{
    side_vector = m_rotation_only * b;
    side_vector = side_vector * getRadius(getAngle(side_vector)) / side_vector.length();
    side_vector = m_rotation_only.inverse() * side_vector;
}

const std::vector<std::pair<double, double>> &CodianManager::getDeltaWallCoordinate() const
{
    return m_delta_wall_coordinate;
}

const std::vector<std::pair<double, double>> &CodianManager::getDeltaWallShrunkCoordinate() const
{
    return m_delta_wall_shrunk_coordinate;
}

bool CodianManager::isInWorkingArea(double x, double y, double z, const double shrink_distance) const
{
    return m_codian->workspace_limit_interface(x, y, z, shrink_distance);
}

bool CodianManager::isInFront(double x_base, double y_base, double z_base) const
{

    bool infront = y_base < m_left_side_vector.getY() &&
                   y_base > m_right_side_vector.getY() &&
                   x_base > m_full_transform.getOrigin().getX();

    return infront;
}

bool CodianManager::isInFrontExclusive(double x_base, double y_base, double z_base, double x_delta, double y_delta) const
{

    double theta = atan2(y_delta, x_delta);
    double r = getRadius(theta);
    double dist_cyl2 = (x_delta * x_delta) + (y_delta * y_delta);
    bool ex_front = (dist_cyl2 > r * r);

    bool infront = y_base < m_left_side_vector.getY() &&
                   y_base > m_right_side_vector.getY() &&
                   x_base > m_full_transform.getOrigin().getX() &&
                   ex_front;

    return infront;
}

bool CodianManager::isBehind(double x_base, double y_base, double z_base) const
{

    bool isbehind = y_base < m_left_side_vector.getY() &&
                    y_base > m_right_side_vector.getY() &&
                    x_base < m_full_transform.getOrigin().getX();

    return isbehind;
}

bool CodianManager::isBehindExclusive(double x_base, double y_base, double z_base, double x_delta, double y_delta) const
{
    double theta = atan2(y_delta, x_delta);
    double r = getRadius(theta);
    double dist_cyl2 = (x_delta * x_delta) + (y_delta * y_delta);
    bool ex_back = (dist_cyl2 > r * r);

    bool isbehind = y_base < m_left_side_vector.getY() &&
                    y_base > m_right_side_vector.getY() &&
                    x_base < m_full_transform.getOrigin().getX() &&
                    ex_back;

    return isbehind;
}

bool CodianManager::getRotationMatrix(const std::string &from, const std::string &to, tf::StampedTransform &rotation_only) const
{

    tf::StampedTransform transform;

    try
    {
        m_listener.waitForTransform(from, to,
                                    ros::Time(0), ros::Duration(3));
        m_listener.lookupTransform(from, to,
                                   ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
        ROS_ERROR("[CodianManager]: %s", ex.what());
        return false;
    }

    rotation_only.setOrigin(tf::Vector3(0, 0, 0));
    rotation_only.setBasis(transform.inverse().getBasis());
    return true;
}

bool CodianManager::getFullMatrix(const std::string &from, const std::string &to, tf::StampedTransform &transform) const
{

    try
    {
        m_listener.waitForTransform(from, to,
                                    ros::Time(0), ros::Duration(3));
        m_listener.lookupTransform(from, to,
                                   ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
        ROS_ERROR("[CodianManager]: %s", ex.what());
        return false;
    }

    return true;
}

bool CodianManager::sampleRandom2DPointinRange(geometry_msgs::Point &random_point, const double &z,
                                                double& min_angle,  double& max_angle,
                                                double& min_radius,  double& max_radius) const
{
  
    std::cout << "min_radius " << min_radius << '\n';
    std::cout << "max_radius " << max_radius << '\n';
    std::cout << "min_angle " << min_angle << '\n';
    std::cout << "max_angle " << max_angle << '\n';
    
    if (min_radius < 0) {ROS_ERROR("min radius less than zero, capping"); min_radius = 0;}
    if (max_radius > 1) {ROS_ERROR("max radius greater than one, capping"); max_radius = 1;}
    if (min_angle > max_angle){ROS_ERROR("min angle greater than max angle, swapping"); std::swap(min_angle, max_angle);}
    
    double angle = fRand(min_angle, max_angle);
    std::cout << "angle " << angle << '\n';
    double rad = getRadius(angle);

    double scale = fRand(min_radius, max_radius);

    double x = rad * scale * cos(angle);
    double y = rad * scale * sin(angle);
    std::cout << "x y " << x << ' ' << y << '\n';
    random_point.x = x;
    random_point.y = y;
    random_point.z = z;

    return isInWorkingArea(x, y, z);

}

bool CodianManager::sampleRandom2DPoint(geometry_msgs::Point &random_point, const double &z) const
{
    double angle = fRand(0, M_PI * 2);
    double rad = getRadius(angle);

    double scale = fRand(0, 1);

    double x = rad * scale * cos(angle);
    double y = rad * scale * sin(angle);

    random_point.x = x;
    random_point.y = y;
    random_point.z = z;

    return isInWorkingArea(x, y, z);
}

bool CodianManager::transformWallPointsToDeltaFrame(const std::vector<std::pair<double, double>> &wall_points, std::vector<std::pair<double, double>> &wall_delta_points) const
{

    tf::StampedTransform transform;
    try
    {
        m_listener.waitForTransform("base_footprint", m_delta_frame_name, ros::Time(0), ros::Duration(3));
        m_listener.lookupTransform("base_footprint", m_delta_frame_name, ros::Time(0), transform);
    }
    catch (tf::TransformException ex)
    {
        ROS_ERROR("%s", ex.what());
        return false;
    }

    assert(wall_points.size() == 2);

    wall_delta_points.clear();

    for (const auto &point : wall_points)
    {
        tf::Vector3 pt;
        pt.setX(point.first);
        pt.setY(point.second);
        pt.setZ(0);

        tf::Vector3 tpo = transform.inverse() * pt;

        std::pair<double, double> ret = std::make_pair(tpo.getX(), tpo.getY());

        wall_delta_points.push_back(ret);
    }
    return true;
}

bool CodianManager::getWallPoints(const double &wall_y_coordinate, std::vector<std::pair<double, double>> &wall_delta_points) const
{

    std::vector<std::pair<double, double>> wall_base_points;
    wall_base_points.push_back(std::make_pair(-10, wall_y_coordinate));
    wall_base_points.push_back(std::make_pair(10, wall_y_coordinate));

    return transformWallPointsToDeltaFrame(wall_base_points, wall_delta_points);
}


std::pair<std::vector<double>, std::vector<double>> intersectionPointsHorizontalLineCircle(double h, double k, double r, double c) {
    std::pair<std::vector<double>, std::vector<double>> intersectionPoints;
    
    // Calculate the discriminant
    double discriminant = r * r - pow(c - k, 2);
    
    // Check if the discriminant is negative (no intersection points)
    if (discriminant < 0) {
        return intersectionPoints;
    }
    
    // Calculate the x-coordinates of the intersection points
    double x1 = h + sqrt(discriminant);
    double x2 = h - sqrt(discriminant);
    
    // Calculate the y-coordinate of the intersection points (same as c)
    
    // Add the intersection points to the vector
    intersectionPoints = std::make_pair(std::vector<double>({x1, c}), std::vector<double>({x2, c}));
    return intersectionPoints;
}

std::vector<double> getVectorWithSmallestFirstElement(const std::pair<std::vector<double>, std::vector<double>>& c1_intersections) {
    // Compare the first elements of the vectors
    if (c1_intersections.first[0] < c1_intersections.second[0]) {
        return c1_intersections.first;
    } else {
        return c1_intersections.second;
    }
}

bool CodianManager::getIntersectionOfBackOfWA(const double& y_coordinate_base, std::pair<double, double>& out_pair)
{

    std::pair<std::vector<double>, std::vector<double>> c1_intersections = intersectionPointsHorizontalLineCircle(m_x_center_base_c1, m_y_center_base_c1, 0.4, y_coordinate_base);
    if (c1_intersections.first.size() != 2) return false;

    std::pair<std::vector<double>, std::vector<double>> c2_intersections = intersectionPointsHorizontalLineCircle(m_x_center_base_c2, m_y_center_base_c2, Lr, y_coordinate_base);
    if (c2_intersections.first.size() != 2) return false;
    
    std::vector<double> c1_intersection_back = getVectorWithSmallestFirstElement(c1_intersections);
    std::vector<double> c2_intersection_back = getVectorWithSmallestFirstElement(c2_intersections);

    tf::Point point_base_c1(c1_intersection_back[0], c1_intersection_back[1], 0.0);
    tf::Point point_delta_int_c1 = m_full_transform_inverse * point_base_c1;

    tf::Point point_base_c2(c2_intersection_back[0], c2_intersection_back[1], 0.0);
    tf::Point point_delta_int_c2 = m_full_transform_inverse * point_base_c2;

    double r_c1 = pow(point_delta_int_c1.getX(), 2) + pow(point_delta_int_c1.getY(), 2);
    double r_c2 = pow(point_delta_int_c2.getX(), 2) + pow(point_delta_int_c2.getY(), 2);

    if (r_c1 < r_c2)
    {
        out_pair = std::make_pair(point_delta_int_c1.getX(), point_delta_int_c1.getY());
    }
    else
    {
        out_pair = std::make_pair(point_delta_int_c2.getX(), point_delta_int_c2.getY());
    }

    return true;
    
}
