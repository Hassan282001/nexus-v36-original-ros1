/*
 * Copyright (c) 2015, Thomas Keh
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

#include "master.h"
#include "core.h"

#include <memory>

namespace kaco
{

	Master::Master()
	{
	}

	Master::~Master()
	{
		if (m_running)
		{
			stop();
		}
	}

	bool Master::start(const std::string busname, const std::string &baudrate)
	{
		bool success = core.start(busname, baudrate);
		if (!success)
		{
			return false;
		}
		m_running = true;

		return true;
	}

	void Master::discover_nodes()
	{
		core.nmt.discover_nodes();
	}

	bool Master::start(const std::string busname, const unsigned baudrate)
	{
		bool success = core.start(busname, baudrate);
		if (!success)
		{
			return false;
		}
		m_running = true;
		return true;
	}

	void Master::stop()
	{
		std::lock_guard<std::mutex> scoped_lock(m_stop_mutex);

		if (m_running)
		{
			m_running = false;
			core.stop();
		}
	}

	size_t Master::num_devices() const
	{
		return m_devices.size();
	}

	Device &Master::get_device(size_t index) const
	{
		assert(m_devices.size() > index);
		return *(m_devices.at(index).get());
	}

	Device &Master::get_device_by_id(size_t node_id) const
	{
		bool found = false;
		for (size_t i = 0; i < m_devices.size(); i++)
		{
			if ((*(m_devices.at(i).get())).get_node_id() == node_id)
			{
				found = true;
				return *(m_devices.at(i).get());
			}
		}

		if (!found)
		{
			std::stringstream ss;
			ss << "Requested Non Existent Node with ID " << node_id;
			throw canopen_error(ss.str());
		}
	}

	void Master::add_device(const uint8_t node_id)
	{
		if (!m_device_alive.test(node_id))
		{
			m_device_alive.set(node_id);
			m_devices.emplace_back(new Device(core, node_id));
		}
		else
		{
			ROS_WARN_STREAM("Device with node ID " << node_id << " already exists. Ignoring...");
		}
	}

	void Master::device_alive_callback(const uint8_t node_id)
	{
		if (!m_device_alive.test(node_id))
		{
			m_device_alive.set(node_id);
			m_devices.emplace_back(new Device(core, node_id));
		}
		else
		{
			ROS_WARN_STREAM("Device with node ID " << node_id << " already exists. Ignoring...");
		}
	}

	void Master::send_sync()
	{
		assert(m_running);
		core.sync.send();
	}

	void Master::start_devices(const std::string &eds_path)
	{
		for (size_t i = 0; i < m_devices.size(); i++)
		{
			m_devices.at(i)->load_dictionary_from_eds(eds_path);
			m_devices.at(i)->start();
		}
	}

} // end namespace kaco