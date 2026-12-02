#include "slam.h"

void adjust_reliability_index(Particle &particle, const std::vector<std::pair<size_t, double>> &kd_tree_landmark_observation_indices)
{
    // Not sure parallelization is worth it here
    // #pragma omp parallel for if(m_parallel_for) default(none) shared(particle)
    for (int i = 0; i < kd_tree_landmark_observation_indices.size(); i++)
    {
        const size_t landmarkIndex = kd_tree_landmark_observation_indices[i].first;

        LandMark *lm = particle.lms().get_landmark_by_index(landmarkIndex);
        bool landmark_affirmation_found = false;
        for (const std::pair<int, int> &currently_associated_landmark_ptr : particle.current_association)
        {

            if (currently_associated_landmark_ptr.first == landmarkIndex)
            {
                lm->reliability_count++;
                landmark_affirmation_found = true;
                break;
            }
        }

        if (!landmark_affirmation_found)
        {
            lm->reliability_count--;
        }
    }
}

void update_current_association_on_landmark_pruning(Particle &p, int lm_index)
{

    for (int i = 0; i < p.current_association.size(); i++)
    {
        if (p.current_association[i].first == lm_index)
        {
            ROS_FATAL("[update_current_association_on_landmark_pruning]: The current associate list for a particle has a landmark that we want to remove. We should only remove landmarks"
                      "that are not in current association, as those are the ones we haven't seen.");
        }
        if (p.current_association[i].first > lm_index)
        {
            p.current_association[i].first -= 1;
        }
    }
}

void update_neg_info_indices(Particle &p, size_t lm_index)
{
    // Remove the entry whose .first is equal to lm_index
    auto it = std::remove_if(p.neg_info_indices_dists.begin(), p.neg_info_indices_dists.end(), 
                             [lm_index](const std::pair<size_t, double>& pair) 
                             {
                                 return pair.first == lm_index;
                             });

    // Erase the removed elements
    p.neg_info_indices_dists.erase(it, p.neg_info_indices_dists.end());

    // Adjust the .first values of elements greater than lm_index
    for (auto& pair : p.neg_info_indices_dists)
    {
        if (pair.first > lm_index)
        {
            pair.first -= 1;
        }
    }
}

void prune_landmarks_with_low_probability(Particle &particle)
{

    for (int lm_index = particle.lms().size() - 1; lm_index >= 0; lm_index--)
    {
        LandMark *lm = particle.lms().get_landmark_by_index(lm_index);

        if (lm->reliability_count <= 0)
        {
            particle.lms().remove_lm_idx(lm_index);
            update_current_association_on_landmark_pruning(particle, lm_index);
            update_neg_info_indices(particle, lm_index);
        }
    }
}

void FastSLAM_BASE::negative_information(Particle &particle)
{
    particle.neg_info_indices_dists.clear();

    ros::Time stamp = ros::Time(0);

    query_kd_tree<Landmarks, my_kd_max_tree_t>(particle.neg_info_indices_dists, particle.current_camera_to_world_transform, m_negative_info_box, particle.lms());

    if (p_debug_association)
    {
        std::cout << "retreived from query" << '\n';
        for (const auto &i : particle.neg_info_indices_dists)
        {
            std::cout << i.first << '\n';
        }
    }

    if (p_debug_association)
    {
        std::cout << "checking against association" << '\n';
        for (const std::pair<int, int> &currently_associated_landmark_ptr : particle.current_association)
        {
            std::cout << currently_associated_landmark_ptr.first << '\n';
        }
    }

    for (const std::pair<int, int> &currently_associated_landmark_ptr : particle.current_association)
    {
        bool found = false;

        for (std::pair<size_t, double> landmark_observation_index_pair : particle.neg_info_indices_dists)
        {
            const size_t landmarkIndex = landmark_observation_index_pair.first;
            if (currently_associated_landmark_ptr.first == landmarkIndex)
            {
                found = true;
                break;
            }
        }
        if (!found)
        {
            // TODO why would this ever happen?
            // ROS_WARN("[FastSLAM_BASE::negative_information]: Kd Query should include every associated landmark %d!", currently_associated_landmark_ptr.first);
            particle.neg_info_indices_dists.push_back(std::make_pair(currently_associated_landmark_ptr.first, 0));
        }
    }
    if (p_debug_association)
    {
        std::cout << "appended kd list" << '\n';
        for (const auto &i : particle.neg_info_indices_dists)
        {
            std::cout << i.first << '\n';
        }
    }
    adjust_reliability_index(particle, particle.neg_info_indices_dists);
    prune_landmarks_with_low_probability(particle);
}
