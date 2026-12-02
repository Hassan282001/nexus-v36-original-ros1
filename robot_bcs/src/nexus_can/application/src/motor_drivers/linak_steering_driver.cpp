#include <motor_drivers/motor_driver.h>

LINAKSteeringDriver::LINAKSteeringDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_map, const bool_map_type &polarity_map, const double_map_type &stroke_map, const string_key_map_type &linak_trajectory_map, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path)
    : LINAKDriver(nh, pnh, id_map, polarity_map, stroke_map, linak_trajectory_map, loop_rate, master, eds_path)
{
}

bool LINAKSteeringDriver::bringupControllers(std::string &error_message)
{
    initializeProfiles();

    string_key_map_type::iterator it = m_trajectory_map.begin();

    while (it != m_trajectory_map.end())
    {

        if (!checkValid((*it).second))
        {
            error_message = "Driver does not have id " + std::to_string((*it).second);
            return false;
        }
        
        ++it;
    }

    if (m_trajectory_map.size())
    {
        t_linak_profile_map profile_map;
        it = m_trajectory_map.begin();
        while (it != m_trajectory_map.end())
        {
            std::shared_ptr<LINAKNode> n = std::dynamic_pointer_cast<LINAKNode>(m_nodes[(*it).second]);
            profile_map[(*it).second] = std::dynamic_pointer_cast<ProfilePositionLinak>(n->getMotionProfile());
            assert(profile_map[(*it).second] != nullptr);
            ++it;
        }

        m_trajectory_controller = std::make_shared<SteeringController>(m_nh, m_pnh, m_trajectory_map, profile_map, m_polarity_map, m_stroke_map, m_loop_rate);
        m_trajectory_map_initialized = true;
    }

    return true;
}