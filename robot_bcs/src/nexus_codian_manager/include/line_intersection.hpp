#ifndef LINE_INTERSECTIONS_H_
#define LINE_INTERSECTIONS_H_

#include <stdint.h>
#include <utility>
#include <float.h>
#include <vector>
#include <iostream>

bool doIntersect(const std::pair<double, double> &A_, const std::pair<double, double> &B_, const std::pair<double, double> &C_, const std::pair<double, double> &D_);

#endif