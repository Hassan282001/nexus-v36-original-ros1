#include <vector>
#include "result.hpp"
#include "particle.hpp"
#include <functional>

class Pso
{

    std::function<double(const std::vector<double> &)> fn;
    int var_size;
    int max_iteration;
    int n_population;
    double chi;
    double c1;
    double c2;
    double globalBest_cost;
    std::vector<double> var_min;
    std::vector<double> var_max;
    std::vector<double> vel_max;
    std::vector<double> vel_min;
    std::vector<double> globalBest_position;
    std::vector<Particle> particles;

public:
    Pso(std::function<double(
            const std::vector<double> &)>
            func,
        int size,
        std::vector<double> &min,
        std::vector<double> &max,
        int max_it,
        int n_pop,
        double phi_1,
        double phi_2);

    ResultPso run();

private:
    void init();
};