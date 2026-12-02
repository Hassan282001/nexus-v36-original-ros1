#pragma once
#include <map>
#include <string>
#include <vector>
#include <ros/ros.h>
#include <stdexcept>
#include "utility/typedefs.h"

template <typename T>
void getMap(const ros::NodeHandle &pnh, const std::string &param_name, std::map<int, T> &output_map)
{

    std::map<std::string, T> string_map;
    if (pnh.getParam(param_name, string_map))
    {
        for (const auto &pair : string_map)
        {
            int key = std::stoi(pair.first);
            output_map[key] = pair.second;
        }
    }
    else
    {
        throw std::runtime_error("Failed to get parameter");
    }
}

template void getMap<int>(const ros::NodeHandle &pnh, const std::string &param_name, std::map<int, int> &output_map);
template void getMap<std::string>(const ros::NodeHandle &pnh, const std::string &param_name, std::map<int, std::string> &output_map);
template void getMap<bool>(const ros::NodeHandle &pnh, const std::string &param_name, std::map<int, bool> &output_map);
template void getMap<double>(const ros::NodeHandle &pnh, const std::string &param_name, std::map<int, double> &output_map);

template <typename T>
void processMap(const ros::NodeHandle &pnh, const std::string &param_name,
                std::function<void(int, T)> processor)
{
    std::map<int, T> temp_map;
    getMap<T>(pnh, param_name, temp_map);

    for (const auto &[key, value] : temp_map)
    {
        int id = key;
        processor(id, value);
    }
}

template <typename T>
inline XmlRpc::XmlRpcValue::Type getTypeByValue()
{
    throw std::runtime_error("XmlRpc::XmlRpcValue type not supported.");
}

template <>
inline XmlRpc::XmlRpcValue::Type getTypeByValue<int>()
{
    return XmlRpc::XmlRpcValue::TypeInt;
}

template <>
inline XmlRpc::XmlRpcValue::Type getTypeByValue<double>()
{
    return XmlRpc::XmlRpcValue::TypeDouble;
}

template <>
inline XmlRpc::XmlRpcValue::Type getTypeByValue<bool>()
{
    return XmlRpc::XmlRpcValue::TypeBoolean;
}

template <>
inline XmlRpc::XmlRpcValue::Type getTypeByValue<std::string>()
{
    return XmlRpc::XmlRpcValue::TypeString;
}
