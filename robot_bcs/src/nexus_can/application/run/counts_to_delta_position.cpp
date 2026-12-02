#include "enDat21_encoder.h"
#include "utility/typedefs.h"
#include <iostream>
#include <iomanip>
#include <memory>
#include "kinematics.hpp"
#include <ros/console.h>

int main()
{

    double id1 = 15661417.000000;
    double id2 = 12506058.000000;
    double id3 = 1126762.000000;

    double_map_type m_homing_map;
    m_homing_map[9] = 15663382;
    m_homing_map[10] = 12503887;
    m_homing_map[11] = 1124797;

    int_map_type m_id_to_index;
    m_id_to_index[9] = 2;
    m_id_to_index[10] = 0;
    m_id_to_index[11] = 1;

    bool_map_type m_polarity_map;
    m_polarity_map[9] = false;
    m_polarity_map[10] = true;
    m_polarity_map[11] = true;

    int_map_type m_gear_map;
    m_gear_map[9] = 31;
    m_gear_map[10] = 35;
    m_gear_map[11] = 31;

    std::unordered_map<uint8_t, std::unique_ptr<EnDat21_EncoderValue>> m_converters;

    int_map_type::const_iterator it = m_id_to_index.begin();
    while (it != m_id_to_index.end())
    {
        m_converters[(*it).second] = std::make_unique<EnDat21_EncoderValue>(m_homing_map[(*it).first], m_gear_map[(*it).first], m_polarity_map[(*it).first]);
        ++it;
    }

    it = m_id_to_index.begin();
    while (it != m_id_to_index.end())
    {
        if ((*it).second == 0)
        {
            m_converters[(*it).second]->countToRad(id2);
        }
        else if ((*it).second == 1)
        {
            m_converters[(*it).second]->countToRad(id3);
        }
        else if ((*it).second == 2)
        {
            m_converters[(*it).second]->countToRad(id1);
        }
        ++it;
    }

    std::cout << "rad " << id1 << ' ' << id2 << ' ' << id3 << '\n';

    std::unique_ptr<codian_td4_kinematics::TD4_Codian> m_td4_codian;
    m_td4_codian = std::make_unique<codian_td4_kinematics::TD4_Codian>(std::vector<std::pair<double, double>>(), std::vector<std::pair<double, double>>());
    Vec3 m_pose;

    if (!m_td4_codian->forward_kinematics(Vec3(id2, id3, id1), m_pose))
    {
        ROS_FATAL("[FATAL]: Invalid Forward Kinematics");
    }
    else
    {
        ROS_INFO_STREAM("vec3: " << std::fixed << std::setprecision(17) << m_pose);
    }
}
