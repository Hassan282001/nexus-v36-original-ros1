
#include "ros_bridge/entry_retreiver.h"
#include "utils.h"
#include "ros/ros.h"
#include "sdo_error.h"

#include "std_msgs/UInt8.h"
#include "std_msgs/UInt16.h"
#include "std_msgs/UInt32.h"
#include "std_msgs/Int8.h"
#include "std_msgs/Int16.h"
#include "std_msgs/Int32.h"
#include "std_msgs/Bool.h"
#include "std_msgs/String.h"

#include <string>

namespace kaco
{

    EntryRetreiver::EntryRetreiver(std::shared_ptr<Device> device, const std::string &entry_name, std::vector<kaco::Value> &relevant_data_vector, std::mutex &mutex, const ReadAccessMethod access_method)
        : m_device(device), m_entry_name(entry_name), m_access_method(access_method), m_relevant_data_vector(relevant_data_vector), m_relevant_data_mutex(mutex)
    {
    }

    void EntryRetreiver::retreive()
    {

        try
        {

            std::lock_guard<std::mutex> lock(m_relevant_data_mutex);
            kaco::Value v = m_device->get_entry(m_entry_name, m_access_method);
            m_relevant_data_vector.push_back(v);
            while (m_relevant_data_vector.size() > 1)
            {
                m_relevant_data_vector.erase(m_relevant_data_vector.begin());
            }
        }
        catch (const sdo_error &error)
        {
        }
        catch (const canopen_error &error)
        {
        }
    }

} // end namespace kaco