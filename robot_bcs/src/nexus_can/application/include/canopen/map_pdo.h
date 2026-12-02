#ifndef MAP_PDO_H_
#define MAP_PDO_H_

#include "device.h"
#include <unordered_map>

void map_rpdo(std::shared_ptr<kaco::Device> &device, const std::unordered_map<std::string, uint8_t> &entry_index_map, uint16_t cobid);
void map_tpdo(std::shared_ptr<kaco::Device> &device, const std::string entry_name, kaco::Entry::ValueChangedCallback callback, const uint16_t cob_id, const uint8_t index);

#endif