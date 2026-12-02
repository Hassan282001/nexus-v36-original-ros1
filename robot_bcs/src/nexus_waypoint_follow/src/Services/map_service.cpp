#include "Services/map_service.hpp"
#include "Services/navigation_tools.hpp"
#include "std_msgs/Float64.h"
#include "std_msgs/Int32.h"

MapService::MapService() {}
MapService::MapService(ros::NodeHandle &nh, std::unique_ptr<ddynamic_reconfigure::DDynamicReconfigure> &ddr)
{
    ddr->registerVariable<double>("navigation_offset", _navigation_offset, boost::bind(&MapService::offset_cb, this, _1), "offset", -0.30, 0.30);
    _offset_pub = nh.advertise<std_msgs::Float64>("waypoint_follow/offset", 1);
    _row_completed_pub = nh.advertise<std_msgs::Int32>("navigation/feedback/row/complete", 1);

    _get_offset_service = nh.advertiseService(
        "navigation/map/offset",
        &MapService::get_offset_service, this);

    std::pair<std::pair<double, double>, std::pair<double, double>> default_segment = {{0, 0}, {0, 0}};
    _segment_publisher = std::make_unique<
        LatchedPublisher<std::pair<std::pair<double, double>, std::pair<double, double>>,
                         nexus_waypoint_follow::Segment>>(nh, default_segment, "navigation/current_segment", [](std::pair<std::pair<double, double>, std::pair<double, double>> &data) -> nexus_waypoint_follow::Segment
                                                          {
                                                                                nexus_waypoint_follow::Segment msg; 
                                                                                msg.start.x = data.first.first;  
                                                                                msg.start.y = data.first.second;  
                                                                                msg.end.x = data.second.first;  
                                                                                msg.end.y = data.second.second;  
                                                                                return msg; });
}
MapService::~MapService() {}

bool MapService::get_offset_service(nexus_waypoint_follow::offset_value::Request &req,
                                    nexus_waypoint_follow::offset_value::Response &rep)
{
    rep.value = _navigation_offset;
    return true;
}
std::vector<std::pair<double, double>> MapService::create_extension(int extension_distance, std::vector<std::pair<double, double>> row)
{
    auto &[first_x, first_y] = row.front();
    auto &[end_x, end_y] = row.back();

    double dx = end_x - first_x;
    double dy = end_y - first_y;
    double length = std::sqrt(dx * dx + dy * dy);
    dx = dx / length;
    dy = dy / length;
    dx = dx * (double)extension_distance;
    dy = dy * (double)extension_distance;
    std::pair<double, double> last = {end_x + dx, end_y + dy};
    std::pair<double, double> first = {first_x - dx, first_y - dy};
    row.insert(row.begin(), first);
    row.push_back(last);
    return row;
}

void MapService::set_map(int extension_distance, std::vector<std::vector<std::pair<double, double>>> paths)
{
    int i = 0;
    for (auto &r : paths)
    {
        std::cout << "========" << i << "========" << std::endl;
        for (auto &p : r)
        {
            auto &[x, y] = p;
            std::cout << "x:" << x << "  y: " << y << std::endl;
        }
        i++;
    }
    //_map = paths;
    _map.clear();
    for (auto &r : paths)
    {
        _map.push_back(create_extension(extension_distance, r));
    }
    i = 0;
    for (auto &r : _map)
    {
        std::cout << "========" << i << "========" << std::endl;
        for (auto &p : r)
        {
            auto &[x, y] = p;
            std::cout << "x:" << x << "  y: " << y << std::endl;
        }
        i++;
    }
    _rows_to_do.clear();
    for (auto &_ : _map)
    {
        _rows_to_do.push_back(false);
    }
}

std::pair<std::pair<double, double>, std::pair<double, double>> MapService::get_segment()
{
    _segment_publisher->publish(_current_segment);
    if (!is_on_crop())
    {
        return _current_segment;
    }
    return NavigationTools::offset_segment(_navigation_offset, _current_segment.first, _current_segment.second);
}
bool MapService::is_previous_segment_on_crop()
{
    int index = get_segment_id() - 1;

    return (index > 1) && (index < _current_row.size() - 1);
}
bool MapService::is_on_crop()
{
    int index = get_segment_id();
    return (index > 1) && (index < _current_row.size() - 1);
}

bool MapService::is_in_row()
{
    int id = get_segment_id();
    return id > 0;
}

int MapService::get_segment_id()
{

    int result = -1;
    auto [_, end] = _current_segment;
    for (int i = 0; i < _current_row.size(); i++)
    {
        if (end == _current_row[i])
        {
            result = i;
            break;
        }
    }
    return result;
}

void MapService::set_previous_segment()
{
    int segment_id = get_segment_id();
    if (segment_id > 1)
    {
        auto [start, _] = _current_segment;
        _current_segment = {_current_row[segment_id - 2], start};
        return;
    }
}

void MapService::set_next_segment()
{
    int segment_id = get_segment_id();
    auto [current_start, current_end] = _current_segment;

    if (segment_id < _current_row.size() - 1)
    {
        bool was_on_crop = is_on_crop();
        _current_segment = {current_end, _current_row[segment_id + 1]};
        if (was_on_crop && !is_on_crop())
        {
            if (_rows_to_do[_current_row_index])
            {
                std_msgs::Int32 msg;
                msg.data = _current_row_index;
                _row_completed_pub.publish(msg);
            }
            _rows_to_do[_current_row_index] = false;
        }
        return;
    }
    reset_offset();

    if (is_map_complete())
        return;

    auto [is_end, index] = get_next_row(current_end);
    if (index == -1)
        return;
    _current_row = _map[index];
    if (is_end)
    {
        std::reverse(_current_row.begin(), _current_row.end());
    }

    _current_segment = {current_end, _current_row.front()};
    _current_row_index = index;
}

double MapService::distance_to_closest_end_of_row(std::pair<double, double> position)
{
    if (_current_row.empty())
    {
        return INT_MAX;
    }
    double d1 = Geometry::compute_distance(position, _current_row[0]);
    double d2 = Geometry::compute_distance(position, _current_row[_current_row.size() - 1]);
    return std::min(d1, d2);
}

bool MapService::is_closest_to_start_point(std::pair<double, double> position)
{
    auto row = _map[get_row_id()];

    double d1 = Geometry::compute_distance(position, row.front());
    double d2 = Geometry::compute_distance(position, row.back());

    return d1 < d2;
}

void MapService::initialise_segment(std::pair<double, double> position, double yaw, SAFETY_STATE safety_state)
{
    std::cout << "safety state : " << safety_state << std::endl;
    assert(!_map.empty());
    std::vector<int> possible_in_row_index;
    for (int i = 0; i < _map.size(); i++)
    {
        double u = NavigationTools::get_normalize_completion(position, _map[i].front(), _map[i].back());
        double distance_start = Geometry::compute_distance(position, _map[i].front());
        double distance_end = Geometry::compute_distance(position, _map[i].back());

        bool inside_row_and_far_from_start_and_end = u < 1.0 && u > 0.0 && (distance_start > 0.3 && distance_end > 0.3);

        if (inside_row_and_far_from_start_and_end)
        {
            possible_in_row_index.push_back(i);
        }
    }

    double min_cte = INT32_MAX;
    int in_row_index = -1;
    int row = -1;
    for (int &i : possible_in_row_index)
    {
        for (int j = 0; j < _map[i].size() - 1; j++)
        {
            double u = NavigationTools::get_normalize_completion(position, _map[i][j], _map[i][j + 1]);
            if (u < 1.0)
            {
                double cte = NavigationTools::evaluate_cross_track_error(position, _map[i][j], _map[i][j + 1]);
                if (abs(cte) < abs(min_cte))
                {
                    min_cte = cte;
                    in_row_index = j;
                    row = i;
                }
                break;
            }
        }
    }
    if (!possible_in_row_index.empty() && abs(min_cte) < 0.3)
    {
        if (safety_state == SAFETY_STATE::RESTRICTED_ZONE)
        {
            _current_row = _map[row];
            _current_row_index = row;
            auto p1 = _map[row][in_row_index];
            auto p2 = _map[row][in_row_index + 1];
            double angle = Geometry::get_angle(p1, p2, yaw);
            if (abs(angle) > (M_PI / 2))
            {
                std::reverse(_current_row.begin(), _current_row.end());
                _current_segment = {p2, p1};
            }
            else
            {
                _current_segment = {p1, p2};
            }
            return;
        }
        else if (safety_state == SAFETY_STATE::SAFETY_ZONE)
        {
            bool todo = _rows_to_do[row];
            if (todo)
            {
                _current_row = _map[row];
                _current_row_index = row;
                if (in_row_index == 0)
                {
                    _current_segment = {_current_row.front(), _current_row[1]};
                }
                else if (in_row_index == _map[row].size() - 2)
                {
                    std::reverse(_current_row.begin(), _current_row.end());
                    _current_segment = {_current_row.front(), _current_row[1]};
                }
                else
                {
                    assert(false);
                }
                return;
            }
        }
    }

    auto [is_end, index] = get_next_row(position);
    if (index == -1)
    {
        _current_row = _map[0];
        _current_row_index = 0;
        _current_segment = {position, position};
        return;
    }

    double min_distance = is_end ? Geometry::compute_distance(position, _map[index].back()) : Geometry::compute_distance(position, _map[index].front());
    _current_row_index = index;
    _current_row = _map[index];

    if (is_end)
        std::reverse(_current_row.begin(), _current_row.end());

    if (min_distance < 0.3)
    {
        _current_segment = {_current_row.front(), _current_row[1]};
    }
    else
    {
        _current_segment = {position, _current_row.front()};
    }
}

std::pair<int, bool> MapService::get_closest_row_info(std::pair<double, double> position)
{
    if (is_on_crop() || is_in_row())
    {
        double distance_start = Geometry::compute_distance(position, _map[_current_row_index].front());
        double distance_end = Geometry::compute_distance(position, _map[_current_row_index].back());
        return {_current_row_index, distance_start < distance_end};
    }

    int index = -1;
    bool is_start = false;
    double min_distance = INT32_MAX;
    for (int i = 0; i < _map.size(); i++)
    {
        double distance_start = Geometry::compute_distance(position, _map[i].front());
        double distance_end = Geometry::compute_distance(position, _map[i].back());
        if (distance_start < min_distance)
        {
            index = i;
            is_start = true;
            min_distance = distance_start;
        }
        if (distance_end < min_distance)
        {
            index = i;
            is_start = false;
            min_distance = distance_end;
        }
    }
    return {index, is_start};
}

std::pair<bool, int> MapService::get_next_row(std::pair<double, double> position)
{
    int index = -1;
    bool is_end = true;
    double min_distance = INT32_MAX;
    for (int i = 0; i < _map.size(); i++)
    {
        if (!_rows_to_do[i])
            continue;

        double distance_start = Geometry::compute_distance(position, _map[i].front());
        double distance_end = Geometry::compute_distance(position, _map[i].back());
        if (distance_start < min_distance)
        {
            index = i;
            is_end = false;
            min_distance = distance_start;
        }
        if (distance_end < min_distance)
        {
            index = i;
            is_end = true;
            min_distance = distance_end;
        }
    }
    return {is_end, index};
}

void MapService::set_task(std::vector<int> task)
{
    for (int i = 0; i < _rows_to_do.size(); i++)
    {
        _rows_to_do[i] = false;
    }
    for (int id : task)
    {
        if (id >= 0 && id < _map.size())
        {
            _rows_to_do[id] = true;
        }
    }
}

bool MapService::is_map_complete()
{
    bool result = false;
    for (bool status : _rows_to_do)
    {
        result |= status;
    }
    return !result;
}

bool MapService::is_map_initialize()
{
    return _current_row.size() > 0 &&
           _map.size() > 0;
}

bool MapService::is_map_available()
{
    return _map.size() > 0;
}

void MapService::offset_cb(double value)
{
    std_msgs::Float64 msg;
    msg.data = value;
    _offset_pub.publish(msg);
    _navigation_offset = value;
}
void MapService::reset_offset()
{
    ROS_INFO("[MAP_SERVICE] : RESET OFFSET");
    dynamic_reconfigure::DoubleParameter d_value;
    d_value.name = "navigation_offset";
    d_value.value = 0.0;
    dynamic_reconfigure::Reconfigure req;
    req.request.config.doubles.push_back(d_value);
    ros::service::call("/nexus/pathmanager/navigation/set_parameters", req.request, req.response);
}
int MapService::get_row_id() { return _current_row_index; }
void MapService::clear()
{
    _current_row.clear();
    _current_row_index = -1;
}

std::vector<std::vector<std::pair<double, double>>> MapService::get_map()
{
    return _map;
}
