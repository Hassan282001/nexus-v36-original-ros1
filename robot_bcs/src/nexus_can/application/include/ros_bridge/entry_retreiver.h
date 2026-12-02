

#pragma once

#include "device.h"
#include "ros/ros.h"
// #include "conversion.h"
#include <string>

namespace kaco
{

	/// This class provides a Publisher implementation for
	/// use with kaco::Bridge. It publishes a value from
	/// a device's dictionary.
	class EntryRetreiver
	{

	public:
		/// Constructor
		/// \param device The CanOpen device
		/// \param entry_name The name of the entry. See device profile.
		/// \param access_method You can choose default/sdo/pdo method. See kaco::Device docs.
		EntryRetreiver(std::shared_ptr<kaco::Device> device, const std::string &entry_name, std::vector<kaco::Value> &relevant_data_vector, std::mutex &mutex, const ReadAccessMethod access_method = ReadAccessMethod::use_default);

		/// \see interface Publisher
		void retreive();

	private:
		std::shared_ptr<Device> m_device;
		std::string m_entry_name;
		ReadAccessMethod m_access_method;

		std::vector<kaco::Value> &m_relevant_data_vector;
		std::mutex &m_relevant_data_mutex;
	};

} // end namespace kaco