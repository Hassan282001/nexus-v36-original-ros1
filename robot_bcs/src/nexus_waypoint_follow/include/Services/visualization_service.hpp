#include <ros/ros.h>

class VisualizationService
{
public:
    VisualizationService();
    VisualizationService(ros::NodeHandle &nh);

    void visualize_map(std::vector<std::vector<std::pair<double, double>>> map);
    void publish_zone(std::vector<std::pair<double, double>> zone);
    void publish_segment(std::pair<std::pair<double, double>, std::pair<double, double>> segment);

private:
    std::pair<std::pair<double, double>, std::pair<double, double>> _last_segment_published = {{0, 0}, {0, 0}};
    ros::Publisher _segment_pub;
    ros::Publisher _zone_pub;
    ros::Publisher _map_pub;
    std::string _world_frame = "map";
};