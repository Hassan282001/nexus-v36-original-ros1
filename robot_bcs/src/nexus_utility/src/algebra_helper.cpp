#include "algebra_helper.hpp"
namespace nexus_utility
{
    double norm(const std::vector<double> &vec)
    {
        double norm = 0;
        for (size_t i = 0; i < vec.size(); i++)
        {
            norm += vec[i] * vec[i];
        }

        norm = sqrt(norm);
        return norm;
    }

    double dot_product(const std::vector<double> &vector_a, const std::vector<double> &vector_b)
    {
        double product = 0;
        for (int i = 0; i < vector_a.size(); i++)
        {
            product = product + vector_a[i] * vector_b[i];
        }
        return product;
    }

    void crossProduct(const std::vector<double> &vect_A, const std::vector<double> &vect_B, std::vector<double> &cross_P)
    {
        cross_P.resize(vect_A.size());

        cross_P[0] = vect_A[1] * vect_B[2] - vect_A[2] * vect_B[1];
        cross_P[1] = vect_A[2] * vect_B[0] - vect_A[0] * vect_B[2];
        cross_P[2] = vect_A[0] * vect_B[1] - vect_A[1] * vect_B[0];
    }

}