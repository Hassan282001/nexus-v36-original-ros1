#include "trajectory_interface.h"

namespace nexus_trajectory
{

    void TrajectoryInterface::rad_to_count_function(Trajectory &trajectory, bool include_gripper)
    {
        assert(m_converter_map.size() > 0);
        std::unordered_map<uint8_t, std::shared_ptr<EnDat21_EncoderValue>>::const_iterator it = m_converter_map.begin();

        while (it != m_converter_map.end())
        {
            assert((*it).second != nullptr);

            if (((*it).first == 3))
            {
                if (include_gripper)
                {

                    for (size_t i = 0; i < trajectory.g_positions.size(); i++)
                    {
                        (*it).second->absoluteRadToCount(trajectory.g_positions[i]);
                        (*it).second->velocityRadToCount(trajectory.g_velocities[i]);
                    }
                    ++it;
                    continue;
                }
                else
                {
                    ++it;
                    continue;
                }
            }
            else
            {
                for (size_t i = 0; i < trajectory.j_positions.size(); i++)
                {
                    (*it).second->absoluteRadToCount(trajectory.j_positions[i][(*it).first]);
                    (*it).second->velocityRadToCount(trajectory.j_velocities[i][(*it).first]);
                }

                ++it;
            }
        }
    }

}