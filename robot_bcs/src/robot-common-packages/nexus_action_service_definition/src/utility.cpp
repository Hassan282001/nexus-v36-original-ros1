#include "action_service_utility.h"

std::string SequenceToString(uint8_t sequence)
{
    switch (sequence)
    {
    case 0:
        return std::string("TYPE_MOVE");
    case 1:
        return std::string("TYPE_MOVE_GRIPPER");
    case 2:
        return std::string("TYPE_GRIPPER_ONLY");
    default:
        throw std::runtime_error("Invalid sequence key");
    }
}

std::string ProfileToString(uint8_t profile)
{
    switch (profile)
    {
        case 0:
            return std::string("TYPE_SPLINE");
        case 1:
            return std::string("TYPE_SPLINE_UP");
        case 2:
            return std::string("TYPE_SPLINE_TWIST");
        case 3:
            return std::string("TYPE_SPLINE_TWIST_UP");
        case 4:
            return std::string("TYPE_PARABOLIC");
        case 5:
            return std::string("TYPE_PARABOLIC_TWIST");
        case 6:
            return std::string("TYPE_STRAIGHT");
        default:
            throw std::runtime_error("Invalid profile key");

    }
}