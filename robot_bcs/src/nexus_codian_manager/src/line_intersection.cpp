#include "line_intersection.hpp"

using namespace std;

double ccw(const std::pair<double, double> &A_, const std::pair<double, double> &B_, const std::pair<double, double> &C_)
{
    return (C_.second - A_.second) * (B_.first - A_.first) > (B_.second - A_.second) * (C_.first - A_.first);
}

bool doIntersect(const std::pair<double, double> &A_, const std::pair<double, double> &B_, const std::pair<double, double> &C_, const std::pair<double, double> &D_)
{
    return (ccw(A_, C_, D_) != ccw(B_, C_, D_)) && (ccw(A_, B_, C_) != ccw(A_, B_, D_));
}
