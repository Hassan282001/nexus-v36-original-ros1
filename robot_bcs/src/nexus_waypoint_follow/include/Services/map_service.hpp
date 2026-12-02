#pragma once
#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <vector>
#include <ddynamic_reconfigure/ddynamic_reconfigure.h>
#include <Services/navigation_tools.hpp>
#include "uwui/latched_publisher.hpp"
#include <nexus_waypoint_follow/Segment.h>
#include <nexus_waypoint_follow/offset_value.h>

class MapService
{
public:
    MapService();
    MapService(ros::NodeHandle &nh, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr);
    ~MapService();

    void set_map(int extension_distance, std::vector<std::vector<std::pair<double, double>>> path);
    void initialise_segment(std::pair<double, double> position, double yaw, SAFETY_STATE safety_state);
    void set_task(std::vector<int> task);

    std::pair<std::pair<double, double>, std::pair<double, double>> get_segment();
    void set_next_segment();
    void set_previous_segment();
    double distance_to_closest_end_of_row(std::pair<double, double> position);
    bool is_closest_to_start_point(std::pair<double, double> position);
    bool is_on_crop();
    bool is_in_row();
    bool is_map_complete();
    bool is_map_initialize();
    bool is_map_available();
    bool is_previous_segment_on_crop();
    void clear();
    int get_row_id();
    std::pair<int, bool> get_closest_row_info(std::pair<double, double> position);
    void reset_offset();
    std::vector<std::vector<std::pair<double, double>>> get_map();

private:
    std::unique_ptr<LatchedPublisher<
        std::pair<std::pair<double, double>, std::pair<double, double>>,
        nexus_waypoint_follow::Segment>>
        _segment_publisher;
    std::vector<std::pair<double, double>> create_extension(int extension_distance, std::vector<std::pair<double, double>> row);
    void offset_cb(double value);
    int get_segment_id();
    std::pair<bool, int> get_next_row(std::pair<double, double> position);
    std::vector<std::vector<std::pair<double, double>>> _map;
    std::pair<std::pair<double, double>, std::pair<double, double>> _current_segment;
    std::vector<std::pair<double, double>> _current_row;
    std::vector<bool> _rows_to_do;
    
    bool get_offset_service(nexus_waypoint_follow::offset_value::Request &req,
                            nexus_waypoint_follow::offset_value::Response &rep);
    ros::ServiceServer _get_offset_service;

    int _current_row_index;

    double _navigation_offset = 0.0;
    ros::Publisher _offset_pub;
    ros::Publisher _row_completed_pub;
};