#include "../include/pso.hpp"
#include <math.h>
#include <algorithm>
#include <random>
#include <algorithm>

static constexpr double INITIAL_GLOBAL_COST = 1e20;

Pso::Pso(std::function<double(const std::vector<double> &)> func,
         int size,
         std::vector<double> &min,
         std::vector<double> &max,
         int max_it,
         int n_pop,
         double phi_1,
         double phi_2) : n_population(n_pop),
                         var_size(size),
                         max_iteration(max_it)
{
    fn = func;
    var_max = max;
    var_min = min;
    double phi = phi_1 + phi_2;
    chi = 2 / (phi - 2 + std::sqrt(std::pow(phi, 2) - 4 * phi));
    c1 = chi * phi_1;
    c2 = chi * phi_2;

    for (int i = 0; i < size; i++)
    {
        vel_max.push_back(0.1 * (var_max[i] - var_min[i]));
        vel_min.push_back(-0.1 * (var_max[i] - var_min[i]));
        globalBest_position.push_back(0);
    }

    for (int i = 0; i < n_population; i++)
    {
        particles.push_back(Particle(var_size));
    }

    globalBest_cost = INITIAL_GLOBAL_COST;
}

void Pso::init()
{
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> rand_dis[var_size];

    // https://en.cppreference.com/w/cpp/numeric/random/uniform_real_distribution
    for (int i = 0; i < var_size; i++)
    {
        rand_dis[i] = std::uniform_real_distribution<>(var_min.at(i), var_max.at(i));
    }

    for (auto &particle : particles)
    {
        for (int i = 0; i < var_size; i++)
        {
            particle.position[i] = rand_dis[i](gen);
            particle.velocity[i] = 0;
        }

        particle.best_position = particle.position;
        particle.cost = fn(particle.position);
        particle.best_cost = particle.cost;

        if (particle.best_cost < globalBest_cost)
        {
            globalBest_cost = particle.best_cost;
            globalBest_position = particle.best_position;
        }
    }
}

ResultPso Pso::run()
{
    init();
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(0, 1);

    // rename 'w' to 'chi'

    for (int it = 0; it < max_iteration; it++)
    {
        for (auto &p : particles)
        {
            for (int i = 0; i < var_size; i++)
            {
                // update on particle path/direction
                p.velocity.at(i) = chi * p.velocity.at(i) + c1 * dis(gen) * (p.best_position.at(i) - p.position.at(i)) + c2 * dis(gen) * (globalBest_position.at(i) - p.position.at(i));

                // min and max value check for velocity
                p.velocity.at(i) = std::max(p.velocity.at(i), vel_min.at(i));
                p.velocity.at(i) = std::min(p.velocity.at(i), vel_max.at(i));

                // update position
                p.position.at(i) = p.position.at(i) + p.velocity.at(i);

                // position check
                if (p.position.at(i) < var_min.at(i) || p.position.at(i) > var_max.at(i))
                {
                    p.velocity.at(i) = -p.velocity.at(i);
                }

                // min and max value check for position
                p.position.at(i) = std::max(p.position.at(i), var_min.at(i));
                p.position.at(i) = std::min(p.position.at(i), var_max.at(i));
            }

            // update particle cost
            p.cost = fn(p.position);

            // check particle best cost
            if (p.cost < p.best_cost)
            {
                p.best_cost = p.cost;
                p.best_position = p.position;
            }

            // check global best cost
            if (p.cost < globalBest_cost)
            {
                globalBest_cost = p.cost;
                globalBest_position = p.position;
            }
        }
    }
    return ResultPso(true, globalBest_cost, globalBest_position);
}
