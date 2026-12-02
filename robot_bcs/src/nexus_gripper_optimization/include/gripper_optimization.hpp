#include <vector>
#include "result.hpp"
#include <ros/ros.h>
#include <actionlib/server/simple_action_server.h>
#include <nexus_msgs/objectPoints.h>
#include <nexus_msgs/objectPoint.h>
#include <nexus_action_service_definition/GripperOptimizationAction.h>

class GripperOptimization
{
    nexus_action_service_definition::GripperOptimizationResult _result;
    std::shared_ptr<actionlib::SimpleActionServer<nexus_action_service_definition::GripperOptimizationAction>> _as;

    bool m_rotation;
    double m_grip_length;
    double m_grip_width;

    double m_margin = 1.0;
    double m_rotation_angle;

    int l_crops = 0;
    int l_weeds = 0;

    std::vector<double> m_current_weed;
    std::vector<std::vector<double>> m_weed_neighbors;
    std::vector<int> m_weed_ids;
    std::vector<std::vector<double>> m_crop_neighbors;

public:
    GripperOptimization(ros::NodeHandle &nh, ros::NodeHandle &pnh);
    GripperOptimization() {}
    ~GripperOptimization() {}

    void run_gripper_opt(
        const nexus_msgs::objectPoints &weed_measurements,
        const nexus_msgs::objectPoints &crop_measurements,
        const std::vector<int> &weed_index,
        const std::vector<int> &crop_index,
        const int idx,
        bool gripper_optimize_rotation,
        const double &initial_gripper_target,
        std::vector<int> &ids,
        double &x,
        double &y,
        double &t,
        bool &success,
        int &num_tries);

    int m_max_try = 5;

private:
    void execute_cb(const nexus_action_service_definition::GripperOptimizationGoalConstPtr &goal);

    double pso_cost(const std::vector<double> &gxyt);

    std::vector<double> double_parabola_cost(const std::vector<double> &xyt, const std::vector<std::vector<double>> &points, double a, double b);

    std::vector<double> crop_cost(const std::vector<double> &gxyt);

    double weed_cost(const std::vector<double> &gxyt);

    double weed_constraint(const std::vector<double> &gxyt);

    std::vector<int> getEnclosedWeeds(std::vector<double> &result);

    ResultPso pso_optimizer(const std::vector<double> &initial_guess);
};
