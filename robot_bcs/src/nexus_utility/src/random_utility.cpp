#include "random_utility.hpp"

namespace nexus_utility
{
    double fRand(double lower_bound, double upper_bound)
    {
        std::uniform_real_distribution<double> unif(lower_bound, upper_bound);
        std::default_random_engine re;
        re.seed(std::chrono::system_clock::now().time_since_epoch().count());
        double a_random_double = unif(re);
        return a_random_double;
    }
}