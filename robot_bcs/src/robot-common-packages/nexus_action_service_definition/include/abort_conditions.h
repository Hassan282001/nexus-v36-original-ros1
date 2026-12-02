#ifndef ABORT_CONDITIONS_H_
#define ABORT_CONDITIONS_H_

#include <stdint.h>

struct ABORT_CONDITIONS
{
    const uint8_t NONE = 0;
    const uint8_t INVALID_SEQUENCE_TYPE = 1;
    const uint8_t INVALID_PROFILE_TYPE = 2;
    const uint8_t INVALID_PROCESSING_SEQUENCE = 3;
    const uint8_t GRIPPER_DISABLED = 4;
    const uint8_t MAX_VELOCITY_VECTOR_INVALID = 5;
    const uint8_t MAX_ACCELERATION_VECTOR_INVALID = 6;
    const uint8_t MAX_VELOCITY_VALUE_INVALID = 7;
    const uint8_t MAX_ACCELERATION_VALUE_INVALID = 8;
    const uint8_t RESOLUTION_INVALID = 9;
    const uint8_t TWIST_VECTOR_INVALID = 10;
    const uint8_t GRIPPER_PAD_INVALID = 11;
    const uint8_t TRAJECTORY_SIZE_INVALID = 12;
    const uint8_t CONTROL_POINTS_INVALID = 13;
    const uint8_t GRIPPER_ACCELERATION_VIOLATED = 14;
    const uint8_t PARABOLIC_OFFSET_INVALID = 15;
    const uint8_t TWIST_TRANSFORMATION_UNINITIALIZED = 16;
    const uint8_t COLLISION_VIOLATION_D2D = 17;
    const uint8_t COLLISION_VIOLATION_WALL = 18;
    const uint8_t WORKSPACE_VIOLATION = 19;
    const uint8_t KINEMATIC_ERROR = 20;
    const uint8_t OPTIMAL_OPTIMIZATION_FAILED = 21;
    const uint8_t PREPARE_FOR_PVT_FAILED_EMPTY = 22;
    const uint8_t PREPARE_FOR_PVT_FAILED_UPPER_BOUNDARY = 23;
    const uint8_t TIMEOUT_ON_TARGET_REACHED = 24;
    const uint8_t AXIS_NOT_ENABLED = 25;
    const uint8_t TWIST_EXTENSION_FAIL = 26;
    const uint8_t PROJECTION_TIME_INVALID = 27;
    const uint8_t GO_UP_HEIGHT_INVALID = 28;
    const uint8_t WALL_VIOLATION = 29;
    
    std::string to_string(uint8_t v) const
    {
        switch (v)
        {
        case 0:
            return "NONE";
        case 1:
            return "INVALID_SEQUENCE_TYPE";
        case 2:
            return "INVALID_PROFILE_TYPE";
        case 3:
            return "INVALID_PROCESSING_SEQUENCE";
        case 4:
            return "GRIPPER_DISABLED";
        case 5:
            return "MAX_VELOCITY_VECTOR_INVALID";
        case 6:
            return "MAX_ACCELERATION_VECTOR_INVALID";
        case 7:
            return "MAX_VELOCITY_VALUE_INVALID";
        case 8:
            return "MAX_ACCELERATION_VALUE_INVALID";
        case 9:
            return "RESOLUTION_INVALID";
        case 10:
            return "TWIST_VECTOR_INVALID";
        case 11:
            return "GRIPPER_PAD_INVALID";
        case 12:
            return "TRAJECTORY_SIZE_INVALID";
        case 13:
            return "CONTROL_POINTS_INVALID";
        case 14:
            return "GRIPPER_ACCELERATION_VIOLATED";
        case 15:
            return "PARABOLIC_OFFSET_INVALID";
        case 16:
            return "TWIST_TRANSFORMATION_UNINITIALIZED";
        case 17:
            return "COLLISION_VIOLATION_D2D";
        case 18:
            return "COLLISION_VIOLATION_WALL";
        case 19:
            return "WORKSPACE_VIOLATION";
        case 20:
            return "KINEMATIC_ERROR";
        case 21:
            return "OPTIMAL_OPTIMIZATION_FAILED";
        case 22:
            return "PREPARE_FOR_PVT_FAILED_EMPTY";
        case 23:
            return "PREPARE_FOR_PVT_FAILED_UPPER_BOUNDARY";
        case 24:
            return "TIMEOUT_ON_TARGET_REACHED";
        case 25:
            return "AXIS_NOT_ENABLED";
        case 26:
            return "TWIST_EXTENSION_FAIL";
        case 27:
            return "PROJECTION_TIME_INVALID";
        case 28:
            return "GO_UP_HEIGHT_INVALID";
        case 29:
            return "WALL_VIOLATION";
        default:
            throw std::runtime_error("Invalid key for abort condition");
        }
    };
};

const ABORT_CONDITIONS _abort_conditions_;

#endif