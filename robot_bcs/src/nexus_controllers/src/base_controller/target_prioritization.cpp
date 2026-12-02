#include "target_prioritization.h"

double DistanceFromBackFunction::eval(nexus_msgs::objectPoint point,
                                      geometry_msgs::Point &delta_pose)
{
    return point.base[0];
}

double GripperDistance2DFunction::eval(nexus_msgs::objectPoint point,
                                       geometry_msgs::Point &delta_pose)
{
    return std::pow(delta_pose.x - point.delta[0], 2) +
           std::pow(delta_pose.y - point.delta[1], 2);
}

double GripperDistance3DFunction::eval(nexus_msgs::objectPoint point,
                                       geometry_msgs::Point &delta_pose)
{
    return std::pow(delta_pose.x - point.delta[0], 2) +
           std::pow(delta_pose.y - point.delta[1], 2) +
           std::pow(delta_pose.z - point.delta[2], 2);
}

std::pair<int, bool> TargetPrioritization::compute(nexus_msgs::objectPoints &weeds,
                                                   nexus_msgs::objectPoints &crops,
                                                   geometry_msgs::Point &delta)
{
    std::vector<Target> targets;
    int index = 0;
    for (auto &w : weeds.boxes)
    {
        Target t;
        t.obj = w;
        t.is_weed = true;
        t.index = index;
        index++;
        targets.push_back(t);
    }
    index = 0;
    for (auto &c : crops.boxes)
    {
        Target t;
        t.obj = c;
        t.index = index;
        index++;
        targets.push_back(t);
    }
    if (targets.size() == 0)
    {
        return {-1, false};
    }
    return _process(targets, delta);
}
std::pair<int, bool> TargetPrioritization::compute(nexus_msgs::objectPoints &weeds,
                                                   geometry_msgs::Point &delta)
{
    std::vector<Target> targets;
    int index = 0;
    if (weeds.boxes.size() == 0)
    {
        return {-1, false};
    }
    for (auto &w : weeds.boxes)
    {
        Target t;
        t.obj = w;
        t.is_weed = true;
        t.index = index;
        index++;
        targets.push_back(t);
    }
    return _process(targets, delta);
}

std::pair<int, bool> TargetPrioritization::_process(std::vector<Target> &targets,
                                                    geometry_msgs::Point &delta_pose)
{
    for (auto &[w, pf] : prio_func)
    {
        for (auto &t : targets)
        {
            t.internal_score = pf->eval(t.obj, delta_pose);
        }
        double min = targets.front().internal_score;
        double max = min;
        for (auto &t : targets)
        {
            if (t.internal_score > max)
                max = t.internal_score;
            if (t.internal_score < min)
                min = t.internal_score;
        }
        const double scale = max - min;
        for (auto &t : targets)
        {
            double score = (t.internal_score - min) / scale * (targets.size() - 1);
            t.score += w * score;
        }
    }
    double min = targets[0].score;
    int index = targets[0].index;
    bool is_weed = targets[0].is_weed;

    for (auto &t : targets)
    {
        if (t.score < min)
        {
            index = t.index;
            is_weed = t.is_weed;
        }
    }
    return {index, !is_weed};
}
