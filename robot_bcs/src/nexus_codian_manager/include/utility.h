#ifndef UTILITY_H_
#define UTILITY_H_

#include <random>
#include <chrono>
#include <sstream>
#include <algorithm>
#include <iterator>
#include <optional>
#include <fstream>
#include "random_utility.hpp"
using namespace nexus_utility;

template <typename Out>
void split(const std::string &s, char delim, Out result);
std::vector<std::string> split(const std::string &s, char delim);

#endif
