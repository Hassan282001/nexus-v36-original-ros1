#include "utility/cast_value.h"
#include <ros/console.h>

bool castValue(const kaco::Value &val, const kaco::Type &type, double &v)
{

    switch (type)
    {
    case kaco::Type::uint8:
        v = double(uint8_t(val));
        break;
    case kaco::Type::uint16:
        v = double(uint16_t(val));
        break;
    case kaco::Type::uint32:
        v = double(uint32_t(val));
        break;
    case kaco::Type::uint64:
        v = double(uint64_t(val));
        break;
    case kaco::Type::int8:
        v = double(int8_t(val));
        break;
    case kaco::Type::int16:
        v = double(int16_t(val));
        break;
    case kaco::Type::int32:
        v = double(int32_t(val));
        break;
    case kaco::Type::int64:
        v = double(int64_t(val));
        break;
    case kaco::Type::real32:
        v = double(val);
        break;
    case kaco::Type::real64:
        v = double(val);
        break;
    case kaco::Type::string:
        ROS_ERROR("string Not supported yet!");
        return false;
    case kaco::Type::boolean:
        ROS_ERROR("bool Not supported yet!");
        return false;
    case kaco::Type::octet_string:
        ROS_ERROR("octet_string Not supported yet!");
        return false;
    case kaco::Type::invalid:
        ROS_ERROR("type is invalid!");
        return false;

    default:
        return false;
    }
    return true;
}