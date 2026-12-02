#include "gripper_optimization.hpp"
#include "pso.hpp"
#include <algorithm>
#include <math.h>
#include <functional>
#include <chrono>
#include <time.h>

GripperOptimization::GripperOptimization(ros::NodeHandle &nh, ros::NodeHandle &pnh)
{

    m_grip_length = pnh.param("gripper_length", 0.1);
    m_grip_width = pnh.param("grip_width", 0.02);
    m_max_try = pnh.param("max_try", 5); // TODO make this 1, we should have this as constant time as possible
    m_margin = pnh.param("margin", 1.0);

    l_crops = 0;
    l_weeds = 0;

    _as = std::make_shared<actionlib::SimpleActionServer<nexus_action_service_definition::GripperOptimizationAction>>(nh, "gripper_optimize", boost::bind(&GripperOptimization::execute_cb, this, _1), false);
    _as->start();
};

double GripperOptimization::pso_cost(const std::vector<double> &gxyt)
{
    auto cost = weed_cost(gxyt);

    if (l_crops != 0)
    {
        auto cropCost = crop_cost(gxyt);

        if (*std::min_element(cropCost.begin(), cropCost.end()) < 0.0)
        {
            cost *= 100000;
        }
    }

    double weedConstraint = weed_constraint(gxyt);

    if (weedConstraint < 0)
    {
        cost *= 100000;
    }

    return cost;
}

std::vector<double> GripperOptimization::double_parabola_cost(
    const std::vector<double> &xyt,
    const std::vector<std::vector<double>> &points,
    double a,
    double b)
{

    if (!(points.size()))
    {
        return std::vector<double>({1.0});
    }

    std::vector<double> max_res(points.size());

    double x = xyt[0];
    double y = xyt[1];

    std::vector<double> pxr;
    pxr.resize(points.size());

    std::vector<double> pyr;
    pyr.resize(points.size());

    double theta;
    if (xyt.size() == 3)
        theta = xyt[2];
    else
        theta = m_rotation_angle;

    std::vector<double> px;
    px.resize(points.size());
    for (int i = 0; i < px.size(); i++)
    {
        px[i] = points[i][0] - x;
    }

    std::vector<double> py;
    py.resize(points.size());
    for (int i = 0; i < py.size(); i++)
    {
        py[i] = points[i][1] - y;
    }

    double cos_t = std::cos(theta);
    double sin_t = std::sin(theta);

    for (int i = 0; i < pxr.size(); i++)
    {
        pxr[i] = cos_t * px[i] - sin_t * py[i];
        pyr[i] = sin_t * px[i] + cos_t * py[i];
    }

    std::for_each(pxr.begin(), pxr.end(), [&a](double &v)
                  { v = std::pow(v / a, 2.0); });
    std::for_each(pyr.begin(), pyr.end(), [&b](double &v)
                  { v = std::pow(v / b, 2.0); });

    for (int i = 0; i < max_res.size(); i++)
    {
        max_res[i] = std::max(pxr[i], pyr[i]) + 1;
    }

    return max_res;
}

std::vector<double> GripperOptimization::crop_cost(const std::vector<double> &gxyt)
{
    std::vector<double> cost;

    cost = double_parabola_cost(gxyt,
                                m_crop_neighbors,
                                m_grip_length * m_margin,
                                m_grip_width * m_margin);

    for (auto &c : cost)
    {
        c -= 2;
    }
    return cost;
}

double GripperOptimization::weed_cost(const std::vector<double> &gxyt)
{
    std::vector<double> cost;
    cost = double_parabola_cost(gxyt,
                                m_weed_neighbors,
                                m_grip_length,
                                m_grip_width);

    std::vector<double> inside_weeds_costs;
    double sum_of_inside_costs = 0;
    double sum_of_costs = 0;

    for (int i = 0; i < cost.size(); i++)
    {
        sum_of_costs += cost[i];
        if (cost[i] <= 2) // if the weed is inside the rectangle
        {
            inside_weeds_costs.push_back(cost[i]);
            sum_of_inside_costs += cost[i];
        }
    }

    if (inside_weeds_costs.size() != 0)
    {
        return sum_of_inside_costs / std::pow(static_cast<double>(inside_weeds_costs.size()), 2);
    }
    else
    {
        return sum_of_costs;
    }
}

double GripperOptimization::weed_constraint(const std::vector<double> &gxyt)
{
    std::vector<std::vector<double>> currentWeed_;
    currentWeed_.push_back(m_current_weed);
    return 2 -
           double_parabola_cost(gxyt,
                                currentWeed_,
                                m_grip_length,
                                m_grip_width)[0];
}

ResultPso GripperOptimization::pso_optimizer(const std::vector<double> &initial_guess)
{
    std::vector<double> var_min(2);
    std::vector<double> var_max(2);

    int var_size = initial_guess.size();

    var_min[0] = (initial_guess.at(0) - m_grip_length / 2);
    var_min[1] = (initial_guess.at(1) - m_grip_length / 2);
    var_max[0] = (initial_guess.at(0) + m_grip_length / 2);
    var_max[1] = (initial_guess.at(1) + m_grip_length / 2);

    if (var_size == 3)
    {
        var_min.push_back(-M_PI / 2);
        var_max.push_back(M_PI / 2);
    }

    Pso pso(std::bind(&GripperOptimization::pso_cost, this, std::placeholders::_1),
            var_size,
            var_min,
            var_max,
            5, 20,
            2.05,
            2.05);

    std::vector<double> best_position;
    ResultPso res;
    for (int i = 0; i < m_max_try; i++)
    {
        res.num_tries = i + 1;
        res = pso.run();
        std::vector<double> crop_c = crop_cost(res.best_position);
        if ((l_crops != 0 && *std::min_element(crop_c.begin(), crop_c.end()) < 0) || weed_constraint(res.best_position) < 0)
        {
            res.success = 0;
        }
        else
        {
            break;
        }
    }
    return res;
}

std::vector<int> GripperOptimization::getEnclosedWeeds(std::vector<double> &result)
{
    std::vector<double> weed, cost;
    std::vector<int> ids;
    std::vector<std::vector<double>> temp_points(1);

    for (int k = 0; k < l_weeds; k++)
    {

        weed = m_weed_neighbors.at(k);
        temp_points[0] = weed;

        cost = double_parabola_cost(result, temp_points, m_grip_length, m_grip_width);

        if (cost.at(0) <= 2)
        {
            ids.push_back(m_weed_ids.at(k));
        }
    }
    return (ids);
}

void GripperOptimization::run_gripper_opt(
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
    int &num_tries)
{
    m_current_weed = std::vector<double>({weed_measurements.boxes[idx].delta[0], weed_measurements.boxes[idx].delta[1]});
    m_weed_neighbors.clear();
    m_crop_neighbors.clear();

    m_weed_ids = weed_index;

    for (const auto &i : weed_index)
    {
        m_weed_neighbors.push_back(std::vector<double>({weed_measurements.boxes[i].delta[0], weed_measurements.boxes[i].delta[1]}));
    }

    for (const auto &i : crop_index)
    {
        m_crop_neighbors.push_back(std::vector<double>({crop_measurements.boxes[i].delta[0], crop_measurements.boxes[i].delta[1]}));
    }

    l_weeds = m_weed_neighbors.size();
    l_crops = m_crop_neighbors.size();

    m_rotation = gripper_optimize_rotation;
    m_rotation_angle = initial_gripper_target;

    if (l_weeds == 0)
    {
        ROS_ERROR("Weed neighbors should have at least one member, i.e., target weed");
        success = false;
        return;
    }

    if (m_weed_ids.size() == 0)
    {
        ROS_ERROR("Weed ids cannot be empty");
        success = false;
        return;
    }

    if (l_weeds == 1 && l_crops == 0) // no neighbor condition
    {
        x = m_current_weed[0];
        y = m_current_weed[1];
        t = 0;
        ids = m_weed_ids;
        success = true;
        num_tries = 0;
        return;
    }

    std::vector<double> starting_point;

    starting_point.push_back(m_current_weed[0]);
    starting_point.push_back(m_current_weed[1]);
    if (m_rotation)
    {
        starting_point.push_back(-m_rotation_angle);
    }

    ResultPso res = pso_optimizer(starting_point);

    num_tries = res.num_tries;

    if (res.success != 1)
    {
        success = false;
        return;
    }
    else
    {
        success = true;

        x = res.best_position[0];
        y = res.best_position[1];

        if (m_rotation)
        {
            t = -res.best_position[2];
        }
        else
        {
            t = m_rotation_angle;
        }

        ids = getEnclosedWeeds(res.best_position);
        return;
    }
}

void GripperOptimization::execute_cb(
    const nexus_action_service_definition::GripperOptimizationGoalConstPtr &goal)
{

    std::vector<int> ids;
    double x;
    double y;
    double t;
    bool success;
    int num_tries;

    nexus_msgs::objectPoints weed_measurements;
    nexus_msgs::objectPoints crop_measurements;
    std::vector<int> weed_index;
    std::vector<int> crop_index;

    int idx;
    bool gripper_optimize_rotation;
    double initial_gripper_target;

    if (!goal->target_weed.array.size())
    {
        _result.success = false;
        _as->setSucceeded(_result);
        return;
    }

    nexus_msgs::objectPoint target;
    target.delta.resize(3);
    target.delta[0] = goal->target_weed.array[0];
    target.delta[1] = goal->target_weed.array[1];

    weed_measurements.boxes.push_back(target);

    idx = 0;
    weed_index.push_back(idx);

    for (auto &data : goal->weed_neighbors.arrays)
    {
        nexus_msgs::objectPoint target;
        target.delta.resize(3);
        target.delta[0] = data.array[0];
        target.delta[1] = data.array[1];
        weed_measurements.boxes.push_back(target);
    }

    int i = 0;
    for (auto &data : goal->crop_neighbors.arrays)
    {
        nexus_msgs::objectPoint target;
        target.delta.resize(3);
        target.delta[0] = data.array[0];
        target.delta[1] = data.array[1];
        crop_measurements.boxes.push_back(target);
        crop_index.push_back(i);
        i++;
    }

    for (auto &i : goal->weed_neighbor_ids)
    {
        weed_index.push_back(i);
    }

    gripper_optimize_rotation = goal->rotation;
    initial_gripper_target = goal->rotation_angle;

    run_gripper_opt(
        weed_measurements,
        crop_measurements,
        weed_index,
        crop_index,
        idx,
        gripper_optimize_rotation,
        initial_gripper_target,
        ids,
        x,
        y,
        t,
        success,
        num_tries);

    _result.success = success;
    _result.num_tries = num_tries;
    _result.x = x;
    _result.y = y;
    _result.t = t;
    _result.ids = ids;
    _as->setSucceeded(_result);
    return;
}
