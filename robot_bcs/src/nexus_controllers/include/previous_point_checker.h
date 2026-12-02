#ifndef PREVIOUS_POINT_CHECKER_H
#define PREVIOUS_POINT_CHECKER_H

#include <nexus_msgs/objectPoint.h>
#include <nexus_msgs/objectPoints.h>
#include <ros/console.h>
#include <mutex>

class PreviousPointChecker
{
public:
    void addVisitedPoint(uint32_t);
    void removeVisitedPoint(uint32_t p);
    void clearPostedLandmarks() { m_posted_landmarks.clear(); }
    void filterPoints(const std::vector<uint32_t> &input, std::vector<uint32_t> &output) const;
    void filterWithChecker(nexus_msgs::objectPoints &measurements);

    PreviousPointChecker()
    {
        m_posted_landmarks.clear();
    }

    void printContents() const
    {
        for (const auto &i : m_posted_landmarks)
        {
            std::cout << (unsigned)i << ' ';
        }
        std::cout << '\n';
    }
    std::vector<uint32_t> m_posted_landmarks;

private:
};

#endif
