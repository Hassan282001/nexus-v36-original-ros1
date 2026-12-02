#ifndef PERMUTATION_H_
#define PERMUTATION_H_

#include <vector>
#include <numeric>
#include <algorithm>

std::vector<std::size_t> sort_permutation(
    const std::vector<double> &vec);

std::vector<std::vector<std::vector<double>>> apply_permutation(
    const std::vector<std::vector<std::vector<double>>> &vec,
    const std::vector<std::size_t> &p);

#endif