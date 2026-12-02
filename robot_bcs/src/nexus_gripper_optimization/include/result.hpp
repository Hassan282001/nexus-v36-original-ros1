#pragma once
#include <vector>

class ResultPso
{
public:
    bool success;
    double cost;
    std::vector<double> best_position;
    int num_tries;
    ResultPso() : success(false),
                  cost(0)
    {
    }
    ResultPso(bool success_in, double cost_in, std::vector<double> &position) : success(success_in),
                                                                                cost(cost_in)
    {
        for (auto &i : position)
        {
            best_position.push_back(i);
        }
    }
    ResultPso(const ResultPso &pso_in) : success(pso_in.success),
                                         cost(pso_in.cost)
    {
        for (auto &data : pso_in.best_position)
        {
            best_position.push_back(data);
        }
    }
};