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

#include <iostream>
#include <chrono>
#include <future>
#include <string>
#include <cassert>

#include "core.h"

namespace kaco
{

	//-------------------------------------------//
	// Linkage to the CAN driver.                //
	// Needs to be in lobal scope!               //
	// TODO: Maybe encapsulate in a driver class //
	//-------------------------------------------//

	/// This struct contains C-strings for
	/// busname and baudrate and is passed
	/// to a CAN driver
	struct CANBoard
	{

		/// Bus name
		const char *busname;

		/// Baudrate
		const char *baudrate;
	};

	/// This type is returned by the CAN driver
	/// to identify the driver instance.
	typedef void *CANHandle;

	extern "C" uint8_t canReceive_driver(CANHandle, Message *);
	extern "C" uint8_t canSend_driver(CANHandle, Message const *);
	extern "C" CANHandle canOpen_driver(CANBoard *);
	extern "C" int32_t canClose_driver(CANHandle);
	extern "C" uint8_t canChangeBaudRate_driver(CANHandle, char *);

	Core::Core()
		: nmt(*this),
		  sdo(*this),
		  pdo(*this),
		  sync(*this),
		  emcy(*this)
	{
	}

	Core::~Core()
	{

		if (m_running)
		{
			stop();
		}
	}

	bool Core::start(const std::string busname, const std::string &baudrate)
	{

		assert(!m_running);

		CANBoard board = {busname.c_str(), baudrate.c_str()};
		m_handle = canOpen_driver(&board);

		if (!m_handle)
		{
			ROS_FATAL("Cannot open the CANOpen device.");
			return false;
		}

		m_running = true;
		m_loop_thread = std::thread(&Core::receive_loop, this, std::ref(m_running));
		return true;
	}

	bool Core::start(const std::string busname, const unsigned baudrate)
	{
		if (baudrate >= 1000000 && baudrate % 1000000 == 0)
		{
			return start(busname, std::to_string(baudrate / 1000000) + "M");
		}
		else if (baudrate >= 1000 && baudrate % 1000 == 0)
		{
			return start(busname, std::to_string(baudrate / 1000) + "K");
		}
		else
		{
			return start(busname, std::to_string(baudrate));
		}
	}

	void Core::stop()
	{

		assert(m_running);

		m_running = false;
		m_loop_thread.detach();

		canClose_driver(m_handle);
	}

	void Core::receive_loop(std::atomic<bool> &running)
	{

		Message message;

		while (running)
		{
			canReceive_driver(m_handle, &message);
			received_message(message);
		}
	}

	void Core::register_receive_callback(const MessageReceivedCallback &callback)
	{
		std::lock_guard<std::mutex> scoped_lock(m_receive_callbacks_mutex);
		m_receive_callbacks.push_back(callback);
	}

	void Core::received_message(const Message &message)
	{

		ROS_DEBUG_STREAM("Received message:");

		// cleaning up old futures
		// remove old futures that are done computation
		if (m_cleanup_futures)
		{
			std::lock_guard<std::mutex> scoped_lock(m_callback_futures_mutex);
			m_callback_futures.remove_if([](const std::future<void> &f)
										 {
			// return true if callback has finished it's computation.
			return (f.wait_for(std::chrono::steady_clock::duration::zero())==std::future_status::ready); });
		}

		// first call registered callbacks
		{
			std::lock_guard<std::mutex> scoped_lock(m_receive_callbacks_mutex);
			for (const MessageReceivedCallback &callback : m_receive_callbacks)
			{
				// The future returned by std::async has to be stored,
				// otherwise the immediately called future destructor
				// blocks until callback has finished.
				std::lock_guard<std::mutex> scoped_lock(m_callback_futures_mutex);
				m_callback_futures.push_front(
					std::async(std::launch::async, callback, message));
			}
		}

		// message.print();
		//  sencondly process known message types
		switch (message.get_function_code())
		{

		case 0:
		{
			ROS_DEBUG_STREAM("NMT Module Control");
			break;
		}

		case 1:
		{
			if (message.cob_id == 0x80)
			{
				ROS_DEBUG_STREAM("Sync");
				break;
			}
			else
			{
				ROS_DEBUG_STREAM("Emergency");
				emcy.process_incoming_message(message);
				break;
			}
		}

		case 2:
		{
			ROS_DEBUG_STREAM("Time stamp");
			break;
		}

		case 3:
		case 5:
		case 7:
		case 9:
		{
			// TODO: This will be process_incoming_tpdo()
			pdo.process_incoming_message(message);
			break;
		}

		case 4:
		case 6:
		case 8:
		case 10:
		{
			// TODO: Implement this for slave functionality
			// 	-> delegate to pdo.process_incoming_rpdo()
			ROS_DEBUG_STREAM("PDO receive");
			break;
		}

		case 11:
		{
			// TODO: This will be process_incoming_server_sdo()
			sdo.process_incoming_message(message);
			break;
		}

		case 12:
		{
			// TODO: Implement this for slave functionality
			// 	-> delegate to sdo.process_incoming_client_sdo()
			ROS_DEBUG_STREAM("SDO (receive/client)");
			break;
		}

		case 14:
		{ // cob id 0x700
			// NMT Error Control
			nmt.process_incoming_message(message);
			break;
		}

		default:
		{
			ROS_DEBUG_STREAM("Unknown message:");
			break;
		}
		}
	}

	void Core::send(const Message &message) const
	{

		if (m_lock_send)
		{
			m_send_mutex.lock();
		}

		uint8_t retval;
		retval = canSend_driver(m_handle, &message);
		if (retval == 1)
			throw std::runtime_error("Can Driver failed to send");

		if (m_lock_send)
		{
			m_send_mutex.unlock();
		}
	}

} // namespace co
