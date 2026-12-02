#ifndef LINEAR_ALGEBRA_FUNCTIONS_H_
#define LINEAR_ALGEBRA_FUNCTIONS_H_
#include <math.h>
#include <vector>

namespace nexus_utility
{
    double norm(const std::vector<double> &vec);
    double dot_product(const std::vector<double> &vector_a, const std::vector<double> &vector_b);
    void crossProduct(const std::vector<double> &vect_A, const std::vector<double> &vect_B, std::vector<double> &cross_P);

}

#endif