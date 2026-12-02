#include "canopen/map_pdo.h"
#include "mapping.h"
#include "entry.h"

void map_rpdo(std::shared_ptr<kaco::Device> &device, const std::unordered_map<std::string, uint8_t> &entry_index_map, const uint16_t cob_id)
{

    assert(entry_index_map.size());

    std::vector<kaco::Mapping> map;
    std::unordered_map<std::string, uint8_t>::const_iterator it = entry_index_map.begin();
    while (it != entry_index_map.end())
    {
        kaco::Mapping mapping;
        mapping.entry_name = (*it).first;
        device->get_entry(mapping.entry_name);
        mapping.offset = (*it).second;
        map.push_back(mapping);

        ++it;
    }

    device->add_transmit_pdo_mapping(cob_id, map);
}

void map_tpdo(std::shared_ptr<kaco::Device> &device, const std::string entry_name, kaco::Entry::ValueChangedCallback callback, const uint16_t cob_id, const uint8_t index)
{

    kaco::Entry &entry = device->get_entry_local(entry_name);
    entry.add_value_changed_callback(std::move(callback));
    device->add_receive_pdo_mapping(cob_id, entry_name, index);
}