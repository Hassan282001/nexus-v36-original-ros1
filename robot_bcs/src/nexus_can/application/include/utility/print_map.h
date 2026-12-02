#ifndef PRINT_MAP_H_
#define PRINT_MAP_H_
#include <unordered_map>
#include "canopen/mode.h"
#include <ros/console.h>

#include "utility/typedefs.h"

void printMap(int_map_type map, std::string prefix);
void printMap(double_map_type map, std::string prefix);
void printMap(mode_map_type map, std::string prefix);
void printMap(bool_map_type map, std::string prefix);
void printMap(std::unordered_map<std::string, std::string> map, std::string prefix);
void printMap(string_map_type map, std::string prefix);
void printMap(string_key_map_type map, std::string prefix);
void printMap(string_double_map_type map, std::string prefix);
void printMap(controller_map_type map, std::string prefix);

#endif