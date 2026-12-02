/*
 * Copyright (c) 2015-2016, Thomas Keh
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *    1. Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *
 *    2. Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *
 *    3. Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "device.h"
#include "core.h"
#include "utils.h"
#include "dictionary_error.h"
#include "sdo_error.h"
#include "global_config.h"
#include "ros/console.h"
#include <cassert>
#include <algorithm>
#include <functional>
#include <memory>
#include <iomanip>

namespace kaco
{

	Device::Device(Core &core, uint8_t node_id)
		: m_core(core), m_node_id(node_id), m_eds_library(m_dictionary, m_name_to_address) {}

	Device::~Device()
	{
	}

	void Device::start()
	{
		m_core.nmt.send_nmt_message(m_node_id, NMT::Command::start_node);
	}

	uint8_t Device::get_node_id() const
	{
		return m_node_id;
	}

	bool Device::has_entry(const std::string &entry_name)
	{
		const std::string name = Utils::escape(entry_name);
		return m_name_to_address.count(name) > 0 && has_entry(m_name_to_address[name].index, m_name_to_address[name].subindex);
	}

	bool Device::has_entry(const uint16_t index, const uint8_t subindex)
	{
		return m_dictionary.count(Address{index, subindex}) > 0;
	}

	Type Device::get_entry_type(const std::string &entry_name)
	{
		const std::string name = Utils::escape(entry_name);
		if (!has_entry(name))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, name);
		}
		return m_dictionary[m_name_to_address[name]].get_type();
	}

	Type Device::get_entry_type(const uint16_t index, const uint8_t subindex)
	{
		if (!has_entry(index, subindex))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, std::to_string(index) + "sub" + std::to_string(subindex));
		}
		return m_dictionary[Address{index, subindex}].get_type();
	}

	Entry &Device::get_entry_local(const std::string &entry_name)
	{
		const std::string name = Utils::escape(entry_name);
		if (!has_entry(name))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, name);
		}
		const Address address = m_name_to_address[name];
		return m_dictionary[address];
	}

	void Device::set_entry_write_access_method(const std::string &entry_name, const WriteAccessMethod access_method)
	{
		const std::string name = Utils::escape(entry_name);
		if (!has_entry(name))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, name);
		}
		const Address address = m_name_to_address[name];
		m_dictionary[address].write_access_method = access_method;
		return;
	}

	const Value &Device::get_entry(const std::string &entry_name, const ReadAccessMethod access_method)
	{
		const std::string name = Utils::escape(entry_name);
		if (!has_entry(name))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, name);
		}
		const Address address = m_name_to_address[name];
		return get_entry(address.index, address.subindex, access_method);
	}

	const Value &Device::get_entry(const uint16_t index, const uint8_t subindex, const ReadAccessMethod access_method)
	{
		if (!has_entry(index, subindex))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, std::to_string(index) + "sub" + std::to_string(subindex));
		}
		Entry &entry = m_dictionary[Address{index, subindex}];
		if (access_method == ReadAccessMethod::sdo || (access_method == ReadAccessMethod::use_default && entry.read_access_method == ReadAccessMethod::sdo))
		{
			ROS_DEBUG_STREAM("[Device::get_entry] SDO update on read.");
			entry.set_value(get_entry_via_sdo(entry.index, entry.subindex, entry.type));
		}
		return entry.get_value();
	}

	void Device::set_entry(const std::string &entry_name, const Value &value, const WriteAccessMethod access_method)
	{
		const std::string name = Utils::escape(entry_name);
		if (!has_entry(name))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, name);
		}
		const Address address = m_name_to_address[name];
		return set_entry(address.index, address.subindex, value, access_method);
	}

	void Device::set_entry(const uint16_t index, const uint8_t subindex, const Value &value, const WriteAccessMethod access_method)
	{
		const std::string index_string = std::to_string(index) + "sub" + std::to_string(subindex);
		if (!has_entry(index, subindex))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, index_string);
		}
		Entry &entry = m_dictionary[Address{index, subindex}];
		if (value.type != entry.type)
		{
			throw dictionary_error(dictionary_error::type::wrong_type, index_string,
								   "Entry type: " + Utils::type_to_string(entry.type) + ", given type: " + Utils::type_to_string(value.type));
		}
		entry.set_value(value);
		if (access_method == WriteAccessMethod::sdo || (access_method == WriteAccessMethod::use_default && entry.write_access_method == WriteAccessMethod::sdo))
		{
			ROS_DEBUG_STREAM("[Device::set_entry] SDO update on write.");
			set_entry_via_sdo(entry.index, entry.subindex, value);
		}
	}

	void Device::add_entry(const uint16_t index, const uint8_t subindex, const std::string &name, const Type type, const AccessType access_type)
	{
		const std::string entry_name = Utils::escape(name);
		if (m_name_to_address.count(entry_name) > 0)
		{
			throw canopen_error("[Device::add_entry] Entry with name \"" + entry_name + "\" already exists.");
		}
		if (has_entry(index, subindex))
		{
			throw canopen_error("[Device::add_entry] Entry with index " + std::to_string(index) + "sub" + std::to_string(subindex) + " already exists.");
		}
		Entry entry(index, subindex, entry_name, type, access_type);
		const Address address{index, subindex};
		m_dictionary.insert(std::make_pair(address, std::move(entry)));
		m_name_to_address.insert(std::make_pair(entry_name, address));
	}

	void Device::add_receive_pdo_mapping(uint16_t cob_id, const std::string &entry_name, uint8_t offset)
	{

		// TODO: update entry's default access method
		{
			std::lock_guard<std::mutex> lock(m_receive_pdo_mappings_mutex);
			std::forward_list<ReceivePDOMapping>::iterator it;
			for (it = m_receive_pdo_mappings.begin(); it != m_receive_pdo_mappings.end(); ++it)
			{
				if ((it->cob_id == cob_id) && (it->offset == offset))
				{
					ROS_WARN_STREAM("[Device]: WARN: Trying to add already registered RPDO with cob_id " << cob_id << " .. Ignoring");
					return;
				}
			}
		}

		const std::string name = Utils::escape(entry_name);

		if (!has_entry(name))
		{
			throw dictionary_error(dictionary_error::type::unknown_entry, name);
		}

		auto p = m_name_to_address[name];

		Entry &entry = m_dictionary[m_name_to_address[name]];

		const uint8_t type_size = Utils::get_type_size(entry.type);

		if (offset + type_size > 8)
		{
			throw dictionary_error(dictionary_error::type::mapping_size, name,
								   "offset (" + std::to_string(offset) + ") + type_size (" + std::to_string(type_size) + ") > 8.");
		}

		ReceivePDOMapping *pdo_temp;

		{
			std::lock_guard<std::mutex> lock(m_receive_pdo_mappings_mutex);
			m_receive_pdo_mappings.push_front({cob_id, name, offset});
			pdo_temp = &m_receive_pdo_mappings.front();
		}

		ReceivePDOMapping &pdo = *pdo_temp;

		// TODO: this only works while add_pdo_received_callback takes callback by value.
		auto binding = std::bind(&Device::pdo_received_callback, this, pdo, std::placeholders::_1);
		m_core.pdo.add_pdo_received_callback(cob_id, std::move(binding));
	}

	void Device::remove_receive_pdo_mapping(uint16_t cob_id)
	{

		m_core.pdo.remove_pdo_received_callback(cob_id);

		{
			std::lock_guard<std::mutex> lock(m_receive_pdo_mappings_mutex);
			m_receive_pdo_mappings.remove_if([cob_id](ReceivePDOMapping i)
											 { return (i.cob_id == cob_id); });
		}
	}

	void Device::remove_all_receive_pdo_mapping()
	{

		std::forward_list<ReceivePDOMapping>::iterator it = m_receive_pdo_mappings.begin();
		while (it != m_receive_pdo_mappings.end())
		{
			m_core.pdo.remove_pdo_received_callback(it->cob_id);
			++it;
		}

		{
			std::lock_guard<std::mutex> lock(m_receive_pdo_mappings_mutex);
			m_receive_pdo_mappings.clear();
		}
	}

	void Device::add_custom_pdo_mapping(uint16_t cob_id)
	{

		std::map<uint16_t, CustomTransmitPDOMapping *>::iterator it;

		for (it = m_custom_transmit_pdo_mappings.begin(); it != m_custom_transmit_pdo_mappings.end(); ++it)
		{
			if (it->first == cob_id)
			{
				ROS_WARN_STREAM("[Device]: WARN: Trying to add already registered Custom TPDO with cob_id " << std::hex << cob_id << " .. Ignoring");
				return;
			}
		}

		std::lock_guard<std::mutex> lock(m_custom_transmit_pdo_mappings_mutex); // unlocks in case of exception

		// Contructor can throw dictionary_error. Letting user handle this.
		CustomTransmitPDOMapping *mapping = new CustomTransmitPDOMapping(m_core, cob_id);

		m_custom_transmit_pdo_mappings.insert(std::pair<uint16_t, CustomTransmitPDOMapping *>(cob_id, mapping));
	}

	void Device::send_custom_pdo(uint16_t cob_id, const std::vector<uint8_t> &data)
	{
		CustomTransmitPDOMapping *pdo_temp;
		{
			std::lock_guard<std::mutex> lock(m_custom_transmit_pdo_mappings_mutex); // unlocks in case of exception
			// Contructor can throw dictionary_error. Letting user handle this.
			pdo_temp = m_custom_transmit_pdo_mappings[cob_id];
		}

		pdo_temp->send(data);
	}
	void Device::add_transmit_pdo_mapping(uint16_t cob_id, const std::vector<Mapping> &mappings, TransmissionType transmission_type, std::chrono::milliseconds repeat_time, const bool pack_full)
	{

		{
			std::lock_guard<std::mutex> lock(m_transmit_pdo_mappings_mutex); // unlocks in case of exception
			std::forward_list<TransmitPDOMapping>::iterator it;
			for (it = m_transmit_pdo_mappings.begin(); it != m_transmit_pdo_mappings.end(); ++it)
			{
				if (it->cob_id == cob_id)
				{
					ROS_WARN_STREAM("[Device]: WARN: Trying to add already registered TPDO with cob_id " << std::hex << cob_id << " .. Ignoring");
					return;
				}
			}
		}

		TransmitPDOMapping *pdo_temp;

		{
			std::lock_guard<std::mutex> lock(m_transmit_pdo_mappings_mutex); // unlocks in case of exception
			// Contructor can throw dictionary_error. Letting user handle this.
			m_transmit_pdo_mappings.emplace_front(m_core, m_dictionary, m_name_to_address, cob_id, transmission_type, repeat_time, mappings);
			pdo_temp = &m_transmit_pdo_mappings.front();
		}

		TransmitPDOMapping &pdo = *pdo_temp;

		if (transmission_type == TransmissionType::ON_CHANGE)
		{

			for (const Mapping &mapping : pdo.mappings)
			{

				const std::string entry_name = Utils::escape(mapping.entry_name);

				// entry exists because check_correctness() == true.
				Entry &entry = m_dictionary.at(m_name_to_address.at(entry_name));
				entry.add_value_changed_callback([entry_name, &pdo, pack_full](const Value &value)
												 { pdo.send(pack_full); });
			}
		}
		else
		{

			if (repeat_time == std::chrono::milliseconds(0))
			{
				ROS_WARN_STREAM("[WARN]: [Device::add_transmit_pdo_mapping] Repeat time is 0. This could overload the bus.");
			}

			pdo.run_periodic_transmitter = true;
			pdo.periodic_transmitter = std::unique_ptr<std::thread>(new std::thread([&pdo, repeat_time, pack_full]()
																					{
																						while (pdo.run_periodic_transmitter)
																						{
																							ROS_DEBUG_STREAM("[Timer thread] Sending periodic PDO.");
																							pdo.send(pack_full);
																							std::this_thread::sleep_for(repeat_time);
																						}
																					}));
		}
	}

	void Device::pdo_received_callback(const ReceivePDOMapping &mapping, std::vector<uint8_t> data)
	{

		ROS_DEBUG_STREAM("[Device::pdo_received_callback] Received a PDO for mapping '" << mapping.entry_name << "'!");
		const std::string entry_name = Utils::escape(mapping.entry_name);

		auto p = m_name_to_address[entry_name];

		Entry &entry = m_dictionary[m_name_to_address[entry_name]];

		const uint8_t offset = mapping.offset;
		const uint8_t type_size = Utils::get_type_size(entry.get_type());

		if (data.size() < offset + type_size)
		{
			// We don't throw an exception here, because this could be a network error.
			ROS_WARN_STREAM("[WARN]: [Device::pdo_received_callback] " << mapping.entry_name << " PDO has wrong size. Ignoring it...");
			return;
		}

		std::vector<uint8_t> bytes(data.begin() + offset, data.begin() + offset + type_size);
		entry.set_value(Value(entry.type, bytes));
	}

	uint16_t Device::get_device_profile_number()
	{
		// Using the address here because this makes read_dictionary_from_eds() shorter...
		uint32_t device_type = get_entry(0x1000); // Device type
		return (device_type & 0xFFFF);
	}

	Value Device::get_entry_via_sdo(uint32_t index, uint8_t subindex, Type type)
	{

		sdo_error last_error(sdo_error::type::unknown);

		for (size_t i = 0; i < Config::repeats_on_sdo_timeout + 1; ++i)
		{
			try
			{
				std::vector<uint8_t> data = m_core.sdo.upload(m_node_id, index, subindex);
				return Value(type, data);
			}
			catch (const sdo_error &error)
			{
				last_error = error;
				if (i < Config::repeats_on_sdo_timeout)
				{
					ROS_DEBUG_STREAM("[Device::get_entry_via_sdo] device " << m_node_id << ' ' << error.what() << " -> Repetition " << i + 1 << " of " << std::to_string(Config::repeats_on_sdo_timeout + 1) << ".");
					std::this_thread::sleep_for(std::chrono::milliseconds(kaco::Config::sdo_response_timeout_ms));
				}
			}
		}

		throw sdo_error(sdo_error::type::response_timeout, "Device::get_entry_via_sdo() device " + std::to_string(m_node_id) + " failed after " + std::to_string(Config::repeats_on_sdo_timeout + 1) + " repeats. Last error: " + std::string(last_error.what()) + " index " + std::to_string(index));
	}

	void Device::set_entry_via_sdo(uint32_t index, uint8_t subindex, const Value &value)
	{

		sdo_error last_error(sdo_error::type::unknown);

		for (size_t i = 0; i < Config::repeats_on_sdo_timeout + 1; ++i)
		{
			try
			{
				const auto &bytes = value.get_bytes();
				m_core.sdo.download(m_node_id, index, subindex, bytes.size(), bytes);
				return;
			}
			catch (const sdo_error &error)
			{
				last_error = error;
				if (i < Config::repeats_on_sdo_timeout)
				{
					ROS_DEBUG_STREAM("[Device::set_entry_via_sdo] device " << m_node_id << ' ' << error.what() << " -> Repetition " << i + 1 << " of " << std::to_string(Config::repeats_on_sdo_timeout + 1) << ".");

					std::this_thread::sleep_for(std::chrono::milliseconds(kaco::Config::sdo_response_timeout_ms));
				}
			}
		}

		throw sdo_error(sdo_error::type::response_timeout, "Device::set_entry_via_sdo() device " + std::to_string(m_node_id) + " failed after " + std::to_string(Config::repeats_on_sdo_timeout + 1) + " repeats. Last error: " + std::string(last_error.what()) + " index: " + std::to_string(index));
	}

	bool Device::load_dictionary_from_eds(const std::string &path)
	{

		m_eds_library.reset_dictionary();
		Config::eds_reader_just_add_mappings = false;		// should be already false...
		Config::eds_reader_mark_entries_as_generic = false; // should be already false...
		EDSReader reader(m_dictionary, m_name_to_address);

		if (!reader.load_file(path))
		{
			return false;
		}

		if (!reader.import_entries())
		{
			return false;
		}

		return true;
	}

	void Device::print_dictionary() const
	{

		using EntryRef = std::reference_wrapper<const kaco::Entry>;
		std::vector<EntryRef> entries;

		for (const auto &pair : m_dictionary)
		{
			if (!pair.second.disabled)
			{
				entries.push_back(std::ref(pair.second));
			}
		}

		// sort by index and subindex
		std::sort(entries.begin(), entries.end(),
				  [](const EntryRef &l, const EntryRef &r)
				  { return l.get() < r.get(); });

		for (const auto &entry : entries)
		{
			entry.get().print();
		}
	}

	void Device::read_complete_dictionary()
	{
		for (auto &pair : m_dictionary)
		{
			try
			{
				get_entry(pair.second.name);
			}
			catch (const sdo_error &error)
			{
				pair.second.disabled = true;
				ROS_DEBUG_STREAM("[Device::read_complete_dictionary] SDO error for field " << pair.second.name << ": " << error.what() << " -> disable entry.");
			}
		}
	}

	const Value Device::m_dummy_value = Value();

} // end namespace kaco
