
#pragma once

#include "master.h"
#include "entry_retreiver.h"
#include <string>
#include <vector>
#include <memory>
#include <forward_list>
#include <mutex>

namespace kaco
{

	/// This class is a bridge between a ROS network and a CanOpen network.
	class Bridge
	{

	public:
		void add_retreiver(const std::string &, std::shared_ptr<EntryRetreiver> retreiver, double loop_rate = 10);
		void remove_retreiver(const std::string &name);

	private:
		std::unordered_map<std::string, std::future<void>> m_futures;

		std::unordered_map<std::string, std::shared_ptr<std::atomic_bool>> m_retreiver_bools;
		std::unordered_map<std::string, std::future<void>> m_retreiver_futures;
	};

} // end namespace kaco