#include <stdint.h>
#include <string>
#include <vector>

#define CHECK_BIT(var, pos) (((var) >> (pos)) & 1)

std::vector<std::string> r88_val_to_string(const uint16_t);
std::vector<std::string> r89_val_to_string(const uint16_t);
std::vector<std::string> r90_val_to_string(const uint16_t);
std::vector<std::string> r91_val_to_string(const uint16_t);
std::vector<std::string> r107_val_to_string(const uint16_t);
std::vector<std::string> r108_val_to_string(const uint16_t);

std::string concatenate_error_string(const std::vector<std::string> &in_vec);
