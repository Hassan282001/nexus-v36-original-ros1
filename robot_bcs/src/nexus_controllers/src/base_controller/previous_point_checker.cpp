#include "previous_point_checker.h"

void PreviousPointChecker::filterPoints(const std::vector<uint32_t> &inputs, std::vector<uint32_t> &outputs) const
{

    for (const auto &input : inputs)
    {

        if (!std::binary_search(m_posted_landmarks.begin(), m_posted_landmarks.end(), input))
        {
            outputs.push_back(input);
        }
    }
}

void PreviousPointChecker::addVisitedPoint(uint32_t v)
{

    if (std::binary_search(m_posted_landmarks.begin(), m_posted_landmarks.end(), v))
    {
        ROS_ERROR("tried to insert already existing id");
    }
    else
    {
        m_posted_landmarks.insert(
            std::upper_bound(m_posted_landmarks.begin(), m_posted_landmarks.end(), v),
            v);
    }
}

void PreviousPointChecker::removeVisitedPoint(uint32_t v)
{

    std::vector<uint32_t>::iterator first = m_posted_landmarks.begin();
    std::vector<uint32_t>::iterator last = m_posted_landmarks.end();

    first = std::lower_bound(first, last, v);

    if ((!(first == last) && !(v < *first)))
    {
        m_posted_landmarks.erase(first);
    }
}

void PreviousPointChecker::filterWithChecker(nexus_msgs::objectPoints &measurements)
{
    std::vector<uint32_t> ids_input;

    for (const auto &i : measurements.boxes)
    {
        ids_input.push_back(i.id);
    }

    std::vector<uint32_t> ids_output;
    this->filterPoints(ids_input, ids_output);

    std::vector<nexus_msgs::objectPoint>::iterator it;
    it = measurements.boxes.begin();

    // TODO use stl algorithms (like count or something)
    while (it != measurements.boxes.end())
    {
        bool found = false;
        for (const auto &i : ids_output)
        {
            if (i == it->id)
            {
                found = true;
                break;
            }
        }

        if (found)
        {
            ++it;
        }
        else
        {
            it = measurements.boxes.erase(it);
        }
    }
}
