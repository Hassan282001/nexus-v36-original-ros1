#include "slam.h"

void printMap(std::map<std::string, std::vector<double>> map, std::string prefix)
{
    std::map<std::string, std::vector<double>>::iterator it = map.begin();
    while (it != map.end())
    {
        std::cout << prefix << ": " << it->first << ": " << it->second[0] << " " << it->second[1] << " " << it->second[2] << '\n';
        ++it;
    }
}

void printMap(std::map<std::string, double> map, std::string prefix)
{
    std::map<std::string, double>::iterator it = map.begin();
    while (it != map.end())
    {
        std::cout << prefix << ": " << it->first << ": " << it->second << '\n';
        ++it;
    }
}

bool SLAMBASE::getBaseCameraTransforms()
{

    tf::StampedTransform transform;
    try
    {
        m_listener.waitForTransform(m_base_frame, m_camera_frame, ros::Time(0), ros::Duration(4));
        m_listener.lookupTransform(m_base_frame, m_camera_frame, ros::Time(0), transform);
    }
    catch (tf::TransformException &ex)
    {
        ROS_ERROR("[SLAMBASE::getBaseCameraTransforms]: %s", ex.what());
        std::cerr << "[SLAMBASE::getBaseCameraTransforms]: " << ex.what() << '\n';
        return false;
    }

    m_base_to_camera_transform_box[m_camera_frame] = transform;
    return true;
}

std::vector<double> SLAMBASE::calculateBox(const std::string &camera, double scale, const double &depth)
{
    double x_top_left = depth * m_x_top_mul[camera];
    double y_top_left = depth * m_y_top_mul[camera];

    double x_middle = depth * m_x_mid_mul[camera];
    double y_middle = depth * m_y_mid_mul[camera];

    double horizontalRadius = std::fabs(x_middle - x_top_left);
    double verticalRadius = std::fabs(y_middle - y_top_left);
    return std::vector<double>({scale * horizontalRadius, scale * verticalRadius, 0.5});
}

void SLAMBASE::update_camera_info(const double &depth)
{

    m_negative_info_box[m_camera_frame] = calculateBox(m_camera_frame, 1.05, depth);
    m_kd_box[m_camera_frame] = calculateBox(m_camera_frame, 1.5, depth);
    m_distance_map[m_camera_frame] = depth;

    if (p_debug_association)
    {
        printMap(m_negative_info_box, "negative info box");
        printMap(m_kd_box, "kd box");
        printMap(m_distance_map, "distance map box");
    }
}
