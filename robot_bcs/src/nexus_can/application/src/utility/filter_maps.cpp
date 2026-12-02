#include "utility/filter_maps.h"
#include "utility/typedefs.h"

template <typename T>
void filterMap(T &map, uint8_t id)
{
    typename T::iterator it = map.begin();

    while (it != map.end())
    {
        if (it->first == id)
        {
            it = map.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

template void filterMap<mode_map_type>(mode_map_type &map, uint8_t id);
template void filterMap<int_map_type>(int_map_type &map, uint8_t id);
template void filterMap<bool_map_type>(bool_map_type &map, uint8_t id);
template void filterMap<double_map_type>(double_map_type &map, uint8_t id);
template void filterMap<string_map_type>(string_map_type &map, uint8_t id);
template void filterMap<controller_map_type>(controller_map_type &map, uint8_t id);
