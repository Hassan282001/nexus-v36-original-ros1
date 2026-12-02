

#include "ros_bridge/bridge.h"
#include "sdo_error.h"
#include "ros/ros.h"

#include <future>

namespace kaco
{

    void Bridge::add_retreiver(const std::string &name, std::shared_ptr<EntryRetreiver> retreiver, double loop_rate)
    {

        auto b = std::make_shared<std::atomic_bool>(true);

        m_retreiver_bools.insert(std::make_pair(name, b));
        m_retreiver_futures.insert(std::make_pair(name,

                                                  std::async(std::launch::async, [retreiver, loop_rate, b, this]()
                                                             {
			ros::Rate rate(loop_rate);
			while(ros::ok()) {
				if ((*b) == false)
				{
					return;
				}
				retreiver->retreive();
				rate.sleep();
			} })

                                                      ));

        assert(m_retreiver_bools.size() == m_retreiver_futures.size());
    }

    void Bridge::remove_retreiver(const std::string &name)
    {

        std::unordered_map<std::string, std::shared_ptr<std::atomic_bool>>::const_iterator got = m_retreiver_bools.find(name);
        if (got == m_retreiver_bools.end())
            return;

        (*m_retreiver_bools[name]) = false;
        m_retreiver_futures[name].get();
        m_retreiver_futures.erase(name);
        m_retreiver_bools.erase(name);

        assert(m_retreiver_bools.size() == m_retreiver_futures.size());
    }

} // end namespace kaco
