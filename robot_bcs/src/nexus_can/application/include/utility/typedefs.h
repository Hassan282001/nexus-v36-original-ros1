
#ifndef TYPE_DEFS_H
#define TYPE_DEFS_H

#include <map>
#include "canopen/mode.h"

enum class CONTROLLER_TYPE
{
    SEVCON,
    LINAK_STEERING,
    LINAK_HEIGHT,
    AMC
};

typedef std::map<int, Mode::OperationMode> mode_map_type;
typedef std::map<int, int> int_map_type;
typedef std::map<int, bool> bool_map_type;
typedef std::map<int, double> double_map_type;
typedef std::map<int, std::string> string_map_type;
typedef std::map<int, CONTROLLER_TYPE> controller_map_type;
typedef std::map<std::string, int> string_key_map_type;
typedef std::map<std::string, bool> string_key_bool_map_type;
typedef std::map<std::string, double> string_double_map_type;

#endif