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

#pragma once

#include <unordered_map>

#include "entry.h"
#include "address.h"

namespace kaco
{

	class Device;

	/// This class provides access to KaCanOpen's EDS library.
	/// It manages device specific as well as generic CanOpen
	/// dictionaries.
	class EDSLibrary
	{

	public:
		/// Constructor.
		/// \param dictionary The dictionary, into which entries will be inserted.
		/// \param name_to_address Mapping from name to address in dictionary (to be created).
		EDSLibrary(std::unordered_map<Address, Entry> &dictionary, std::unordered_map<std::string, Address> &name_to_address);

		/// Resets the dictionary and the name-address mapping.
		void reset_dictionary();

		/// Returns the path to the most recently loaded EDS file.
		std::string get_most_recent_eds_file_path() const;

	private:
		/// Reference to the dictionary
		std::unordered_map<Address, Entry> &m_dictionary;

		/// Reference to the address-name mapping
		std::unordered_map<std::string, Address> &m_name_to_address;
	};

} // end namespace kaco