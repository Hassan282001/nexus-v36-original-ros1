#include "motor_drivers/motor_driver.h"

AMCDriver::AMCDriver(ros::NodeHandle &nh, ros::NodeHandle &pnh, const mode_map_type &id_modes, const int_map_type &gear_map, const bool_map_type &polarity_map, const std::vector<int_map_type> &trajectory_maps, const double_map_type &homing_map, const std::vector<std::string> &delta_frame_name_list, const std::vector<std::string> &delta_ee_name_list, const double &loop_rate, std::shared_ptr<kaco::Master> master, const std::string &eds_path, const string_map_type &node_to_delta_name_map)
    : DS402Driver(nh, pnh, id_modes, gear_map, polarity_map, loop_rate, master, eds_path), m_trajectory_maps(trajectory_maps), m_delta_frame_name_list(delta_frame_name_list), m_delta_ee_name_list(delta_ee_name_list), m_node_to_delta_name_map(node_to_delta_name_map)

{
    m_homing_map = homing_map;
    m_encoder_health_window = m_pnh.param("encoder_health_window", 0.5);
    if (m_encoder_health_window < 0 || m_encoder_health_window > 1)
        throw std::logic_error("encoder health threshold invalid, must be in range 0->1");

    for (size_t i = 0; i < m_trajectory_maps.size(); i++)
    {
        m_trajectory_maps_initialized.push_back(false);
        std::shared_ptr<TrajectoryController> ptr;
        m_trajectory_controllers.push_back(std::move(ptr));
    }

    m_collision_checker = std::make_shared<CollisionCheck>();
    m_collision_mtx = std::make_shared<std::mutex>();
}

AMCDriver::~AMCDriver()
{
}

bool AMCDriver::initializeBrakeServices(std::string &description)
{
    string_map_type::iterator it = m_node_to_delta_name_map.begin();
    string_key_bool_map_type initialized_service_map;

    while (it != m_node_to_delta_name_map.end())
    {
        std::string delta_name = it->second;
        initialized_service_map[delta_name] = false;
        ++it;
    }

    it = m_node_to_delta_name_map.begin();

    while (it != m_node_to_delta_name_map.end())
    {

        std::string delta_name = it->second;
        if (initialized_service_map[delta_name])
        {
            ++it;
            continue;
        }

        ROS_INFO("Initializing disengage service client for %s", delta_name.c_str());

        std::string service_name = delta_name + "_brake";

        if (!(ros::service::waitForService(service_name, ros::Duration(1))))
        {
            ROS_ERROR("%s Service not found!", service_name.c_str());
            description += service_name;
            description += " Service not found!\n";
            return false;
        }
        else
        {
            std::shared_ptr<ros::ServiceClient> srv = std::make_shared<ros::ServiceClient>(m_nh.serviceClient<nexus_action_service_definition::deltaBrakes>(service_name));
            ROS_INFO("Disengage service for %s registered", delta_name.c_str());
            m_disengage_service_map[delta_name] = srv;
            initialized_service_map[delta_name] = true;
            m_brake_called_service_map[delta_name] = false;
        }

        ++it;
    }

    return true;
}

bool AMCDriver::disEngageBrakes(uint8_t id)
{
    std::lock_guard<std::mutex> lck(m_brake_mutex);
        
    std::string delta_name = m_node_to_delta_name_map[id];

    if (m_brake_called_service_map[delta_name])
    {
        return true;
    }

    if (m_disengage_service_map[delta_name] == nullptr)
    {
        ROS_ERROR("Disengage service for %s is nullptr", delta_name.c_str());
        return false;
    }
    else
    {

        nexus_action_service_definition::deltaBrakes::Request rqt;
        nexus_action_service_definition::deltaBrakes::Response resp;

        if (delta_name == "left_delta")
        {
            rqt.engage_left = false;
        }
        else if (delta_name == "mid_delta")
        {
            rqt.engage_mid = false;
        }
        else if (delta_name == "right_delta")
        {
            rqt.engage_right = false;
        }

        try
        {
            ROS_INFO("Calling Brake Service for %s", delta_name.c_str());
            m_disengage_service_map[delta_name]->call(rqt, resp);
        }
        catch (...)
        {
            ROS_FATAL("exception when calling disengage service");
            return false;
        }

        m_brake_called_service_map[delta_name] = true;
        return true;
    }
}

bool AMCDriver::getTrajectoryControllerIndex(uint8_t node_id, uint8_t &traj_index) const
{
    for (size_t i = 0; i < m_trajectory_maps.size(); i++)
    {
        int_map_type::const_iterator it = m_trajectory_maps[i].begin();
        while (it != m_trajectory_maps[i].end())
        {
            uint8_t tid = it->first;

            if (tid == node_id)
            {
                traj_index = i;
                return true;
            }

            ++it;
        }
    }
    return false;
}

void AMCDriver::removeGroupController(uint8_t node_id)
{
    uint8_t traj_index;

    if (getTrajectoryControllerIndex(node_id, traj_index))
    {

        if (m_trajectory_maps_initialized[traj_index])
        {
            ROS_WARN_STREAM("[AMCDriver]: Removing trajectory controller: " << (unsigned)traj_index);
            m_trajectory_controllers[traj_index].reset();
            m_trajectory_maps_initialized[traj_index] = false;
        }
    }
    
}

bool AMCDriver::isInExcludedList(uint8_t nodeid)
{
    return (std::find(m_nodes_to_exclude.begin(), m_nodes_to_exclude.end(), nodeid) != m_nodes_to_exclude.end());
}

bool AMCDriver::enableNodes(std::string &description, std::string& technical_error_message, std::string& summary_error_message, std::string& recommended_action_message)
{
    for (const auto& node_pair : m_nodes) {
        if (!(std::dynamic_pointer_cast<DS402Node>(node_pair.second)->hasStarted()))
        {
            ROS_ERROR_STREAM("Node " << (unsigned)node_pair.first << " has not been started, so it cannot be enabled");
            description += "Node ";
            description += (unsigned)node_pair.first;
            description += " has not been started, so it cannot be enabled";

            technical_error_message = description;
            summary_error_message = "N/A";
            recommended_action_message = "Restart Stack, and if same problem, escalate to senior engineering";
            return false;
        }
    }
    

    std::vector<std::future<bool>> futures;

    for (auto& node_pair : m_nodes) {
        if (isInExcludedList(node_pair.first)) {
            continue;
        }

        futures.push_back(std::async(std::launch::async, [this, &node_pair, &description, &technical_error_message, &summary_error_message, &recommended_action_message] {
            bool ret = disEngageBrakes(node_pair.first);

            if (!ret) {
                ROS_ERROR_STREAM("Failed to Disengage Brake for " << (unsigned)node_pair.first);
                description += "/Failed to disengage brake for node ";
                description += std::to_string((unsigned)node_pair.first);
                description += "/";

                technical_error_message = description;
                summary_error_message = "N/A\n";
                recommended_action_message = "Unexpected SW error, escalate to senior Eng\n";
                return false;
            }

            haltNode(node_pair.first, false);

            if (!enableNode(node_pair.first, description)) {
                // Note: You may need to adjust the next line if the cast is different
                std::dynamic_pointer_cast<AMCNode>(node_pair.second)->operationEnableFailHandle(description);
                technical_error_message = description;
                summary_error_message = "Node with id ";
                summary_error_message += std::to_string(node_pair.first);
                summary_error_message += " which is an AMC node, has failed to enter operation enabled state, which usually indicates that the motor power is compromised\n";

                recommended_action_message = "**Operations**\n";
                recommended_action_message += "1. Restart stack, if it fails with the same error, escalate to senior Engineering\n";
                return false;
            }

            ROS_INFO("[AMCDriver]: Enabled Node %d", (unsigned)node_pair.first);

            return true;
        }));
    }

    bool all_nodes_enabled = true;

    for (auto& future : futures) {
        bool ret = future.get();
        if (!ret) {
            all_nodes_enabled = false;
        }
    }

    return all_nodes_enabled;

}

bool AMCDriver::isTrajectoryStop(uint8_t node_id)
{
    uint8_t traj_index;
    if (getTrajectoryControllerIndex(node_id, traj_index))
    {
        if (m_trajectory_maps_initialized[traj_index])
        {
            assert(m_trajectory_controllers[traj_index] != nullptr);
            return m_trajectory_controllers[traj_index]->isStop();
        }
        else
        {
            ROS_WARN_STREAM("trajectory controller not initialized for node " << (unsigned)node_id);
            return true;
        }
    }
    else
    {
        ROS_WARN_STREAM("No trajectory controller corresponding to " << (unsigned)node_id);
        return true;
    }
}

bool AMCDriver::isInGroupController(uint8_t node_id)
{

    for (auto trajectory_map : m_trajectory_maps)
    {
        int_map_type::const_iterator it = trajectory_map.begin();
        while (it != trajectory_map.end())
        {
            uint8_t tid = it->first;
            if (tid == node_id)
            {;
                return true;
            }
            ++it;
        }
        return false;
    }
}

bool AMCDriver::initializeTrajectoryController(uint8_t index)
{

    if (!m_trajectory_maps[index].size())
        return true;

    int_map_type::iterator it = m_trajectory_maps[index].begin();

    ROS_INFO_STREAM("[AMCDriver]: Initializing trajectory controller " << (unsigned)index);

    while (it != m_trajectory_maps[index].end())
    {

        if (!checkValid((*it).first))
        {
            ROS_ERROR_STREAM("Trajectory index " << (unsigned)index << " does not have node " << (unsigned)((*it).first));
            return false;
        }
        ++it;
    }

    t_status_word_map status_map;
    t_interpolated_profile_map profile_map;

    it = m_trajectory_maps[index].begin();
    while (it != m_trajectory_maps[index].end()){
        std::shared_ptr<AMCNode> n = std::dynamic_pointer_cast<AMCNode> (m_nodes[(*it).first]);

        status_map[(*it).first] = n->getStatusHandler();
        profile_map[(*it).first] = std::dynamic_pointer_cast<InterpolatedPosition>(n->getMotionProfile());

        assert(status_map[(*it).first] != nullptr);
        assert(profile_map[(*it).first] != nullptr);

        ++it;
    }

    std::shared_ptr<TrajectoryController> traj_controller = std::make_shared<TrajectoryController>(m_nh, m_pnh, m_master->core, status_map, profile_map, m_trajectory_maps[index], m_gear_map, m_polarity_map, m_homing_map, m_delta_frame_name_list[index], m_delta_ee_name_list[index], m_loop_rate, m_collision_checker, m_collision_mtx);
    m_trajectory_controllers[index] = traj_controller;
    m_trajectory_maps_initialized[index] = true;
    return true;
}

void AMCDriver::startActionServers()
{
    for (size_t i = 0; i < m_trajectory_maps.size(); i++)
    {
        if (m_trajectory_maps[i].size())
        {
            std::shared_ptr<TrajectoryController> controller = std::dynamic_pointer_cast<TrajectoryController>(m_trajectory_controllers[i]);
            controller->startActionServer();
        }
    }
}

void AMCDriver::filterAMCMaps()
{

    std::vector<uint8_t> to_remove;

    for (auto &amc_id_mode : m_id_modes)
    {
        bool found = false;

        for (auto &map : m_trajectory_maps)
        {
            for (auto &joint : map)
            {
                if (amc_id_mode.first == joint.first)
                    found = true;
            }
        }

        if (!found)
        {
            to_remove.push_back(amc_id_mode.first);
        }
    }

    for (auto id : to_remove)
    {
        filterMap<mode_map_type>(m_id_modes, id);
        filterMap<int_map_type>(m_gear_map, id);
        filterMap<bool_map_type>(m_polarity_map, id);
        filterMap<double_map_type>(m_homing_map, id);
        filterMap<string_map_type>(m_node_to_delta_name_map, id);
    }
}

void AMCDriver::filterMaps(uint8_t id)
{

    filterMap<mode_map_type>(m_id_modes, id);
    filterMap<int_map_type>(m_gear_map, id);
    filterMap<bool_map_type>(m_polarity_map, id);
    filterMap<double_map_type>(m_homing_map, id);
    filterMap<string_map_type>(m_node_to_delta_name_map, id);

    int_map_type empty_map;

    filterMap<int_map_type>(m_trajectory_maps[0], id);
    if (id == 1 || id == 2 || id == 3)
    {
        m_trajectory_maps[0] = empty_map;
    }
    if (m_trajectory_maps[0].size() < 3)
    {
        m_trajectory_maps[0] = empty_map;
    }

    filterMap<int_map_type>(m_trajectory_maps[1], id);
    if (id == 5 || id == 6 || id == 7)
    {
        m_trajectory_maps[1] = empty_map;
    }
    if (m_trajectory_maps[1].size() < 3)
    {
        m_trajectory_maps[1] = empty_map;
    }

    filterMap<int_map_type>(m_trajectory_maps[2], id);
    if (id == 9 || id == 10 || id == 11)
    {
        m_trajectory_maps[2] = empty_map;
    }
    if (m_trajectory_maps[2].size() < 3)
    {
        m_trajectory_maps[2] = empty_map;
    }

    filterAMCMaps();
}

void addIfMissing(std::vector<uint8_t> &vec, uint8_t id)
{
    if (!(std::find(vec.begin(), vec.end(), id) != vec.end()))
    {
        vec.push_back(id);
    }
}

bool AMCDriver::readAndFilter(std::string &result_description, bool &delta_left, bool &delta_mid, bool &delta_right)
{

    double_map_type health_values;

    {

        boost::mutex::scoped_lock lock(m_node_mutex);
    
        for (auto& node_pair : m_nodes) {
    
            std::shared_ptr<AMCNode> n = std::dynamic_pointer_cast<AMCNode> (node_pair.second);
            if (n == nullptr)
            {
                ROS_FATAL_STREAM("[AMCDriver::readAndFilter] Node with id " << (unsigned)node_pair.first << " does not exist");
                return false;
            }

            if (!(n->hasStarted()))
            {
                ROS_FATAL_STREAM("[AMCDriver::readAndFilter] Node with id " << (unsigned)node_pair.first << " has not started");
                return false;
            }

            health_values[node_pair.first] = n->readEncoderHealth(); 
        }   

    }

    m_nodes_to_exclude.clear();

    double_map_type::iterator it = health_values.begin();

    result_description = "Encoder Healths: \n";

    while (it != health_values.end())
    {

        result_description += "Node ";
        result_description += std::to_string(it->first);
        result_description += ": ";
        result_description += std::to_string(it->second);

        if (it->second < 1 - m_encoder_health_window)
        {

            m_nodes_to_exclude.push_back(it->first);
            ROS_WARN_STREAM("Encoder Health For node " << (unsigned)it->first << " is " << it->second << " which is below " << std::to_string(1 - m_encoder_health_window) << " and will be filtered out");
            result_description += ": BAD";
        }
        else
        {
            result_description += ": GOOD";
        }

        result_description += "\n";

        ++it;
    }

    delta_left = true;
    delta_mid = true;
    delta_right = true;

    for (int i = 0; i < m_nodes_to_exclude.size(); i++)
    {
        if (m_nodes_to_exclude[i] == 1 || m_nodes_to_exclude[i] == 2 || m_nodes_to_exclude[i] == 3)
            delta_left = false;
        if (m_nodes_to_exclude[i] == 5 || m_nodes_to_exclude[i] == 6 || m_nodes_to_exclude[i] == 7)
            delta_mid = false;
        if (m_nodes_to_exclude[i] == 9 || m_nodes_to_exclude[i] == 10 || m_nodes_to_exclude[i] == 11)
            delta_right = false;
    }

    if (!delta_left)
    {
        result_description += "DISABLING LEFT DELTA\n";
        ROS_WARN("Disabling left delta");

        addIfMissing(m_nodes_to_exclude, 1);
        addIfMissing(m_nodes_to_exclude, 2);
        addIfMissing(m_nodes_to_exclude, 3);
        addIfMissing(m_nodes_to_exclude, 4);
    }

    if (!delta_mid)
    {
        result_description += "DISABLING MID DELTA\n";
        ROS_WARN("Disabling mid delta");
        addIfMissing(m_nodes_to_exclude, 5);
        addIfMissing(m_nodes_to_exclude, 6);
        addIfMissing(m_nodes_to_exclude, 7);
        addIfMissing(m_nodes_to_exclude, 8);
    }

    if (!delta_right)
    {
        result_description += "DISABLING RIGHT DELTA\n";
        ROS_WARN("Disabling right delta");

        addIfMissing(m_nodes_to_exclude, 9);
        addIfMissing(m_nodes_to_exclude, 10);
        addIfMissing(m_nodes_to_exclude, 11);
        addIfMissing(m_nodes_to_exclude, 12);
    }

    for (int i = 0; i < m_nodes_to_exclude.size(); i++)
    {
        filterMaps(m_nodes_to_exclude[i]);
    }
    return true;
}

bool AMCDriver::bringupControllers(std::string &error_message)
{
    bool ret;
    initializeProfiles();
    ret = initializeTrajectoryControllers(error_message);
    if (ret)
        startActionServers();
    return ret;
}

bool AMCDriver::initializeTrajectoryControllers(std::string &error_message)
{

    assert(m_trajectory_maps.size() == 3);

    uint8_t active_deltas = 0;
    for (size_t i = 0; i < m_trajectory_maps.size(); i++)
    {
        bool ret = initializeTrajectoryController(i);

        if (!ret)
        {
            ROS_ERROR_STREAM("Failed to initialize controller index " << i);
            error_message = "Failed to initialize controller index " + std::to_string(i);
            return ret;
        }

        if (m_trajectory_maps[i].size())
        {
            active_deltas++;
        }
    }

    uint8_t num_collision_initialized_robots = 0;
    if (active_deltas >= 1)
    {
        num_collision_initialized_robots = m_collision_checker->initialize();
    }

    bool left_active = false;
    bool mid_active = false;
    bool right_active = false;

    if (m_trajectory_maps[0].size())
    {
        left_active = true;
    }
    if (m_trajectory_maps[1].size())
    {
        mid_active = true;
    }
    if (m_trajectory_maps[2].size())
    {
        right_active = true;
    }

    ROS_INFO("[AMCDriver]: Active Deltas %d %d %d", left_active, mid_active, right_active);

    if (!(active_deltas == num_collision_initialized_robots))
    {
        ROS_WARN("Failed to initialize collision avoidance, because of missing TF");
        error_message = "Failed to initialize collision avoidance, because of missing TF";
        return false;
    }

    uint8_t left_index;
    uint8_t mid_index;
    uint8_t right_index;

    if (left_active)
    {
        left_index = m_trajectory_controllers[0]->m_collision_index;
    }

    if (mid_active)
    {
        mid_index = m_trajectory_controllers[1]->m_collision_index;
    }

    if (right_active)
    {
        right_index = m_trajectory_controllers[2]->m_collision_index;
    }

    if (left_active && mid_active)
    {
        m_collision_checker->add_leg_collision_pairs(left_index, mid_index, 0, 0);
        m_collision_checker->add_leg_collision_pairs(left_index, mid_index, 1, 2);
    }

    if (mid_active && right_active)
    {
        m_collision_checker->add_leg_collision_pairs(mid_index, right_index, 0, 0);
        m_collision_checker->add_leg_collision_pairs(mid_index, right_index, 1, 2);
    }

    if (left_active)
        m_collision_checker->add_nogo_check(left_index);
    if (right_active)
        m_collision_checker->add_nogo_check(right_index);
    
    return true;
}

void AMCDriver::initializeProfiles()
{
    for (auto& node_pair : m_nodes) {

        if (isInExcludedList(node_pair.first)) continue;

        std::shared_ptr<AMCNode> n = std::dynamic_pointer_cast<AMCNode>(node_pair.second);
        n->bringUpProfile();
    }
}
