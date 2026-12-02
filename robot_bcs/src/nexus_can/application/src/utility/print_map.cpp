#include "utility/print_map.h"

void printMap(int_map_type map, std::string prefix)
{
    int_map_type::iterator it = map.begin();
    while (it != map.end())
    {
        ROS_INFO_STREAM(prefix << " " << (unsigned)(*it).first << ' ' << (unsigned)(*it).second);
        ++it;
    }
}

void printMap(double_map_type map, std::string prefix)
{
    double_map_type::iterator it = map.begin();
    while (it != map.end())
    {
        ROS_INFO_STREAM(prefix << " " << (unsigned)(*it).first << ' ' << (*it).second);
        ++it;
    }
}

void printMap(mode_map_type map, std::string prefix)
{
    mode_map_type::iterator it = map.begin();
    while (it != map.end())
    {
        ROS_INFO_STREAM(prefix << " " << (unsigned)(*it).first << ' ' << (*it).second);
        ++it;
    }
}

void printMap(bool_map_type map, std::string prefix)
{
    bool_map_type::iterator it = map.begin();
    while (it != map.end())
    {
        ROS_INFO_STREAM(prefix << " " << (unsigned)(*it).first << ' ' << (*it).second);
        ++it;
    }
}

void printMap(std::unordered_map<std::string, std::string> map, std::string prefix)
{
    std::unordered_map<std::string, std::string>::iterator it = map.begin();
    while (it != map.end())
    {
        ROS_INFO_STREAM(prefix << " " << (*it).first << ' ' << (*it).second);
        ++it;
    }
}

void printMap(string_map_type map, std::string prefix)
{
    string_map_type::iterator it = map.begin();
    while (it != map.end())
    {
        ROS_INFO_STREAM(prefix << " " << (unsigned)(*it).first << ' ' << (*it).second);
        ++it;
    }
}

void printMap(string_key_map_type map, std::string prefix)
{
    string_key_map_type::iterator it = map.begin();
    while (it != map.end())
    {
        ROS_INFO_STREAM(prefix << " " << (*it).first << ' ' << (unsigned)(*it).second);
        ++it;
    }
}

void printMap(string_double_map_type map, std::string prefix)
{
    string_double_map_type::iterator it = map.begin();
    while (it != map.end())
    {
        ROS_INFO_STREAM(prefix << " " << (*it).first << ' ' << (*it).second);
        ++it;
    }
}

void printMap(controller_map_type map, std::string prefix)
{
    controller_map_type::iterator it = map.begin();
    while (it != map.end())
    {
        std::string msg;

        switch (it->second)
        {
        case CONTROLLER_TYPE::SEVCON:
            msg = "SEVCON";
            break;
        case CONTROLLER_TYPE::LINAK_STEERING:
            msg = "LINAK_STEERING";
            break;
        case CONTROLLER_TYPE::LINAK_HEIGHT:
            msg = "LINAK_HEIGHT";
            break;
        case CONTROLLER_TYPE::AMC:
            msg = "AMC";
            break;
        }
        ROS_INFO_STREAM(prefix << " " << (*it).first << ' ' << msg);
        ++it;
    }
}