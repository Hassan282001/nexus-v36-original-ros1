#pragma once
#include <geometry_msgs/Point.h>
#include <nexus_msgs/objectPoint.h>
#include <nexus_msgs/objectPoints.h>

struct Target
{
    int index = 0;
    double score = 0;
    double internal_score = 0;
    bool is_weed = false;
    nexus_msgs::objectPoint obj;
};

class PrioritizationFunction
{
public:
    virtual ~PrioritizationFunction() = default;
    virtual double eval(nexus_msgs::objectPoint point,
                        geometry_msgs::Point &delta_pose) = 0;
};

class TargetPrioritization
{
public:
    TargetPrioritization() {}
    ~TargetPrioritization() {}
    std::pair<int, bool> compute(nexus_msgs::objectPoints &weeds,
                                 nexus_msgs::objectPoints &crops,
                                 geometry_msgs::Point &delta);
    std::pair<int, bool> compute(nexus_msgs::objectPoints &weeds,
                                 geometry_msgs::Point &delta);
    template <typename T>
    void add(double weight)
    {
        prio_func.push_back({weight, std::make_unique<T>()});
    }

private:
    std::pair<int, bool> _process(std::vector<Target> &targets,
                                  geometry_msgs::Point &delta_pose);
    std::vector<std::pair<double, std::unique_ptr<PrioritizationFunction>>>
        prio_func;
};
class DistanceFromBackFunction : public PrioritizationFunction
{
public:
    DistanceFromBackFunction() {}
    ~DistanceFromBackFunction() {}
    double eval(nexus_msgs::objectPoint point, geometry_msgs::Point &delta_pose);
};
class GripperDistance2DFunction : public PrioritizationFunction
{
public:
    GripperDistance2DFunction() {}
    ~GripperDistance2DFunction() {}
    double eval(nexus_msgs::objectPoint point, geometry_msgs::Point &delta_pose);
};
class GripperDistance3DFunction : public PrioritizationFunction
{
public:
    GripperDistance3DFunction() {}
    ~GripperDistance3DFunction() {}
    double eval(nexus_msgs::objectPoint point, geometry_msgs::Point &delta_pose);
};
