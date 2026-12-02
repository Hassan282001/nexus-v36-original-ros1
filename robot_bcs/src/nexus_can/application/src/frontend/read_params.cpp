#include "frontend/ros_frontend.h"
#include "frontend/ros_frontend_helpers.h"
#include "utility/print_map.h"
#include "utility/filter_maps.h"

void RosFrontEnd::assertOverlappingids(string_key_map_type map_a, string_key_map_type map_b)
{
    for (const auto &joint_a : map_a)
    {
        auto it = std::find_if(map_b.begin(), map_b.end(), [&](const auto &joint_b)
                               { return joint_a.second == joint_b.second; });

        if (it != map_b.end())
        {
            throw std::runtime_error("overlapping joint ids! " + std::to_string(joint_a.second) + " and " + std::to_string(it->second));
        }
    }
}

void RosFrontEnd::readControllerMap()
{
    string_map_type controller_temp;
    getMap<std::string>(m_pnh, "controller_map", controller_temp);

    for (const auto &[key, value] : controller_temp)
    {
        int id = key;
        if (value == "AMC")
            m_controller_map[id] = CONTROLLER_TYPE::AMC;
        else if (value == "LINAK_STEERING")
            m_controller_map[id] = CONTROLLER_TYPE::LINAK_STEERING;
        else if (value == "LINAK_HEIGHT")
            m_controller_map[id] = CONTROLLER_TYPE::LINAK_HEIGHT;
        else if (value == "SEVCON")
            m_controller_map[id] = CONTROLLER_TYPE::SEVCON;
    }
}

void RosFrontEnd::readGearMaps()
{
    processMap<int>(m_pnh, "gear_map",
                    [&](int id, int value)
                    {
                        if (!(m_controller_map.count(id)))
                            return;
                        const auto &controller = m_controller_map.at(id);
                        if (controller == CONTROLLER_TYPE::AMC)
                            m_amc_gear_map[id] = value;
                        else if (controller == CONTROLLER_TYPE::SEVCON)
                            m_sevcon_gear_map[id] = value;
                        else
                            throw std::runtime_error("[RosFrontEnd]: controller selected in gear map " + std::to_string(id));
                    });
}

void RosFrontEnd::readPolarityMaps()
{
    processMap<int>(m_pnh, "polarity_map",
                    [&](int id, int value)
                    {
                        if (!(m_controller_map.count(id)))
                            return;
                        const auto &controller = m_controller_map.at(id);
                        if (controller == CONTROLLER_TYPE::AMC)
                            m_amc_polarity_map[id] = value;
                        else if (controller == CONTROLLER_TYPE::LINAK_STEERING)
                            m_linak_steering_polarity_map[id] = value;
                        else if (controller == CONTROLLER_TYPE::LINAK_HEIGHT)
                            m_linak_height_polarity_map[id] = value;
                        else if (controller == CONTROLLER_TYPE::SEVCON)
                            m_sevcon_polarity_map[id] = value;
                        else
                            throw std::runtime_error("[RosFrontEnd]: controller selected in polarity map " + std::to_string(id));
                    });
}

void RosFrontEnd::readProfileMap()
{
    processMap<int>(m_pnh, "profile_map",
                    [&](int id, int value)
                    {
                        if (!(m_controller_map.count(id)))
                            return;
                        const auto &controller = m_controller_map.at(id);
                        if (controller == CONTROLLER_TYPE::AMC)
                            m_amc_id_modes[id] = Mode::OperationMode(value);
                        else if (controller == CONTROLLER_TYPE::LINAK_STEERING)
                            m_linak_steering_id_modes[id] = Mode::OperationMode(value);
                        else if (controller == CONTROLLER_TYPE::LINAK_HEIGHT)
                            m_linak_height_id_modes[id] = Mode::OperationMode(value);
                        else if (controller == CONTROLLER_TYPE::SEVCON)
                            m_sevcon_id_modes[id] = Mode::OperationMode(value);
                        else
                            throw std::runtime_error("[RosFrontEnd]: controller selected in profile map " + std::to_string(id));
                    });
}

void RosFrontEnd::readStrokeMap()
{
    processMap<double>(m_pnh, "stroke_map",
                       [&](int id, double value)
                       {
                           if (!(m_controller_map.count(id)))
                               return;
                           const auto &controller = m_controller_map.at(id);
                           if (controller == CONTROLLER_TYPE::LINAK_STEERING)
                               m_linak_steering_stroke_map[id] = value;
                           else if (controller == CONTROLLER_TYPE::LINAK_HEIGHT)
                               m_linak_height_stroke_map[id] = value;
                           else
                               throw std::runtime_error("[RosFrontEnd]: controller selected in stroke_map " + std::to_string(id));
                       });
}

void RosFrontEnd::readAMCDeltaNameMap()
{
    processMap<std::string>(m_pnh, "delta_name_map",
                            [&](int id, const std::string &value)
                            {
                                if (!(m_controller_map.count(id)))
                                    return;
                                const auto &controller = m_controller_map.at(id);
                                if (controller == CONTROLLER_TYPE::AMC)
                                    m_amc_delta_name_map[id] = value;
                                else
                                    throw std::runtime_error("[RosFrontEnd]: ID selected in delta name map does not correspond to controller map " + std::to_string(id));
                            });
}

void RosFrontEnd::readHomingMap()
{
    processMap<double>(m_pnh, "homing_map",
                       [&](int id, double value)
                       {
                           if (!(m_controller_map.count(id)))
                               return;
                           if (m_controller_map.at(id) == CONTROLLER_TYPE::AMC)
                               m_amc_homing_map[id] = value;
                       });
}

void RosFrontEnd::readAMCTrajectoryMap()
{
    m_pnh.param<int>("num_trajectory_controllers", m_num_trajectory_controllers, 0);
    m_pnh.param<bool>("/delta_left_active", m_delta_left_active, false);
    m_pnh.param<bool>("/delta_mid_active", m_delta_mid_active, false);
    m_pnh.param<bool>("/delta_right_active", m_delta_right_active, false);
    if (!(m_delta_left_active || m_delta_mid_active || m_delta_right_active))
        return;

    m_amc_trajectory_maps.resize(3);
    for (int i = 0; i < m_num_trajectory_controllers; i++)
    {
        if (((i == 0) && !m_delta_left_active) || ((i == 1) && !m_delta_mid_active) || ((i == 2) && !m_delta_right_active))
        {
            m_amc_trajectory_maps[i] = {};
            continue;
        }

        std::map<std::string, int> map_temp;
        assert(m_pnh.hasParam("trajectory_index_map_" + std::to_string(i)));
        m_pnh.getParam("trajectory_index_map_" + std::to_string(i), map_temp);

        int_map_type trajectory_map;
        for (auto &[key, value] : map_temp)
        {
            int id = std::stoi(key);
            if (!(m_controller_map.count(id)))
                continue;
            if (m_controller_map.at(id) != CONTROLLER_TYPE::AMC)
                throw std::runtime_error("[RosFrontEnd]: controller selected in trajectory map " + std::to_string(id));
            trajectory_map[id] = value;
        }
        m_amc_trajectory_maps[i] = trajectory_map;
    }

    readListParam<std::string>("delta_frame_name_list", m_delta_frame_name_list);
    readListParam<std::string>("delta_ee_name_list", m_delta_ee_name_list);
}

void RosFrontEnd::readLinakTrajectoryMap()
{
    if (!m_pnh.getParam("linak_trajectory_map", m_linak_trajectory_map))
    {
        throw std::runtime_error("Failed to get parameter");
    }
}

void RosFrontEnd::readLinakFrameMap()
{
    if (!m_pnh.getParam("linak_frame_map", m_linak_frame_map))
    {
        throw std::runtime_error("Failed to get parameter");
    }
}

void RosFrontEnd::readParameters()
{
    bool using_amc;
    bool using_steering_linak;
    bool using_height_linak;
    bool using_sevcon;

    m_pnh.param<bool>("/using_amc", using_amc, false);
    m_pnh.param<bool>("/using_steering_linak", using_steering_linak, false);
    m_pnh.param<bool>("/using_height_linak", using_height_linak, false);
    m_pnh.param<bool>("/using_sevcon", using_sevcon, false);

    if (m_pnh.hasParam("exclusion_list"))
    {
        readListParam<int>("exclusion_list", m_exclusion_list);
    }

    readControllerMap();
    for (auto id : m_exclusion_list)
    {
        filterMap<controller_map_type>(m_controller_map, id);
    }

    bool found_amc = false;
    bool found_steering_linak = false;
    bool found_height_linak = false;
    bool found_sevcon = false;

    for (const auto &[id, controller_type] : m_controller_map)
    {
        if (controller_type == CONTROLLER_TYPE::AMC)
            found_amc = true;
        if (controller_type == CONTROLLER_TYPE::LINAK_STEERING)
            found_steering_linak = true;
        if (controller_type == CONTROLLER_TYPE::LINAK_HEIGHT)
            found_height_linak = true;
        if (controller_type == CONTROLLER_TYPE::SEVCON)
            found_sevcon = true;
    }

    m_using_amc = using_amc & found_amc;
    m_using_steering_linak = using_steering_linak & found_steering_linak;
    m_using_height_linak = using_height_linak & found_height_linak;
    m_using_sevcon = using_sevcon & found_sevcon;

    if (m_using_amc)
        readStringParam("amc_eds_path", m_amc_eds_path, "");
    if (m_using_sevcon)
        readStringParam("sevcon_eds_path", m_sevcon_eds_path, "");
    if (m_using_steering_linak || m_using_height_linak)
        readStringParam("linak_eds_path", m_linak_eds_path, "");

    m_pnh.param<double>("loop_rate", m_loop_rate, 20);

    readGearMaps();
    readPolarityMaps();
    readProfileMap();

    if (m_using_steering_linak || m_using_height_linak)
    {
        readStrokeMap();
    }

    if (m_using_steering_linak)
    {
        readLinakTrajectoryMap();
    }

    if (m_using_height_linak)
    {
        readLinakFrameMap();
    }

    if (m_using_steering_linak || m_using_height_linak)
    {
        assertOverlappingids(m_linak_trajectory_map, m_linak_frame_map);
    }

    if (m_using_amc)
    {
        readAMCDeltaNameMap();
        readAMCTrajectoryMap();
        readHomingMap();
    }

    filterMaps();
    if (m_using_amc)
        filterAMCMaps();
    if (m_using_steering_linak || m_using_height_linak)
        filterLINAKMaps();
    printMaps();
}

void RosFrontEnd::printMaps()
{
    std::string prefix = "[RosFrontEnd]: ID/ControllerType-Map: ";
    printMap(m_controller_map, prefix);

    if (m_using_amc)
    {

        prefix = "[RosFrontEnd]: AMC-ID/Modes-Map: ";
        printMap(m_amc_id_modes, prefix);

        prefix = "[RosFrontEnd]: AMC-ID/Gear-Map: ";
        printMap(m_amc_gear_map, prefix);

        prefix = "[RosFrontEnd]: AMC-ID/Polarity-Map: ";
        printMap(m_amc_polarity_map, prefix);

        prefix = "[RosFrontEnd]: AMC-ID/Homing-Map: ";
        printMap(m_amc_homing_map, prefix);

        prefix = "[RosFrontEnd]: AMC-ID/Delta-Name-Map: ";
        printMap(m_amc_delta_name_map, prefix);

        prefix = "[RosFrontEnd]: AMC-ID/Trajectory-Map: ";
        for (auto i : m_amc_trajectory_maps)
        {
            if (!i.size())
            {
                ROS_INFO_STREAM("Map empty!");
            }
            else
            {
                printMap(i, prefix);
            }
        }
    }

    if (m_using_steering_linak)
    {
        prefix = "[RosFrontEnd]: LINAK-STEERING-ID/Modes-Map: ";
        printMap(m_linak_steering_id_modes, prefix);

        prefix = "[RosFrontEnd]: LINAK-STEERING-ID/Polarity-Map: ";
        printMap(m_linak_steering_polarity_map, prefix);

        prefix = "[RosFrontEnd]: LINAK-STEERING-ID/Stroke-Map: ";
        printMap(m_linak_steering_stroke_map, prefix);

        prefix = "[RosFrontEnd]: LINAK-ID/Trajectory-Map: ";
        printMap(m_linak_trajectory_map, prefix);
    }

    if (m_using_height_linak)
    {
        prefix = "[RosFrontEnd]: LINAK-HEIGHT-ID/Modes-Map: ";
        printMap(m_linak_height_id_modes, prefix);

        prefix = "[RosFrontEnd]: LINAK-HEIGHT-ID/Polarity-Map: ";
        printMap(m_linak_height_polarity_map, prefix);

        prefix = "[RosFrontEnd]: LINAK-HEIGHT-ID/Stroke-Map: ";
        printMap(m_linak_height_stroke_map, prefix);

        prefix = "[RosFrontEnd]: LINAK-ID/Frame-Map: ";
        printMap(m_linak_frame_map, prefix);
    }

    if (m_using_sevcon)
    {
        prefix = "[RosFrontEnd]: SEVCON-ID/Modes-Map: ";
        printMap(m_sevcon_id_modes, prefix);

        prefix = "[RosFrontEnd]: SEVCON-ID/Gear-Map: ";
        printMap(m_sevcon_gear_map, prefix);

        prefix = "[RosFrontEnd]: SEVCON-ID/Polarity-Map: ";
        printMap(m_sevcon_polarity_map, prefix);

        ROS_INFO_STREAM("[RosFrontEnd]: SEVCON OPERATION MODE: " << m_sevcon_id_modes.size() << "-wheel drive");
    }
}
void RosFrontEnd::filterLINAKMaps()
{
    std::vector<uint8_t> to_remove;

    auto filterFunc = [&](auto &map, const mode_map_type &mode_map)
    {
        for (auto &joint : map)
        {
            if (std::none_of(mode_map.begin(), mode_map.end(),
                             [&](const auto &linak_id_mode)
                             { return linak_id_mode.first == joint.second; }))
            {
                to_remove.push_back(joint.second);
            }
        }

        for (auto id : to_remove)
        {
            for (auto it = map.begin(); it != map.end();)
            {
                if (it->second == id)
                {
                    it = map.erase(it);
                }
                else
                {
                    ++it;
                }
            }
        }
        to_remove.clear();
    };

    filterFunc(m_linak_trajectory_map, m_linak_steering_id_modes);
    filterFunc(m_linak_frame_map, m_linak_height_id_modes);
}

void RosFrontEnd::filterAMCMaps()
{
    std::vector<uint8_t> to_remove;

    for (auto &amc_id_mode : m_amc_id_modes)
    {
        if (std::none_of(m_amc_trajectory_maps.begin(), m_amc_trajectory_maps.end(), [&](const auto &map)
                         { return std::any_of(map.begin(), map.end(), [&](const auto &joint)
                                              { return amc_id_mode.first == joint.first; }); }))
        {
            to_remove.push_back(amc_id_mode.first);
        }
    }

    for (auto id : to_remove)
    {
        filterMap<mode_map_type>(m_amc_id_modes, id);
        filterMap<int_map_type>(m_amc_gear_map, id);
        filterMap<bool_map_type>(m_amc_polarity_map, id);
        filterMap<double_map_type>(m_amc_homing_map, id);
        filterMap<string_map_type>(m_amc_delta_name_map, id);
    }
}

void RosFrontEnd::filterMaps()
{

    auto resetIfEmptyOrIdMatch = [&](int_map_type &map, const std::initializer_list<uint8_t> &ids)
    {
        for (auto id : ids)
        {
            if (map.find(id) == map.end())
            {
                map.clear();
                break;
            }
        }
        if (map.size() < 3)
        {
            map.clear();
        }
    };

    for (auto id : m_exclusion_list)
    {
        if (m_using_amc)
        {
            filterMap<mode_map_type>(m_amc_id_modes, id);
            filterMap<int_map_type>(m_amc_gear_map, id);
            filterMap<bool_map_type>(m_amc_polarity_map, id);
            filterMap<double_map_type>(m_amc_homing_map, id);
            filterMap<string_map_type>(m_amc_delta_name_map, id);
        }

        if (m_using_steering_linak)
        {
            filterMap<mode_map_type>(m_linak_steering_id_modes, id);
            filterMap<bool_map_type>(m_linak_steering_polarity_map, id);
            filterMap<double_map_type>(m_linak_steering_stroke_map, id);
        }

        if (m_using_height_linak)
        {
            filterMap<mode_map_type>(m_linak_height_id_modes, id);
            filterMap<bool_map_type>(m_linak_height_polarity_map, id);
            filterMap<double_map_type>(m_linak_height_stroke_map, id);
        }

        if (m_using_sevcon)
        {
            filterMap<mode_map_type>(m_sevcon_id_modes, id);
            filterMap<int_map_type>(m_sevcon_gear_map, id);
            filterMap<bool_map_type>(m_sevcon_polarity_map, id);
        }

        filterMap<controller_map_type>(m_controller_map, id);

        if (m_using_amc)
        {
            for (int i = 0; i < 3; ++i)
            {

                filterMap<int_map_type>(m_amc_trajectory_maps[i], id);
            }

            resetIfEmptyOrIdMatch(m_amc_trajectory_maps[0], {1, 2, 3});
            resetIfEmptyOrIdMatch(m_amc_trajectory_maps[1], {5, 6, 7});
            resetIfEmptyOrIdMatch(m_amc_trajectory_maps[2], {9, 10, 11});
        }
    }
}
