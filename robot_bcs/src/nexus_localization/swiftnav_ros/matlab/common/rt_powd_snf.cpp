#include "common.h"

double rt_powd_snf(double u0, double u1)
{
  double y;
  double d0;
  double d1;
  if (std::isnan(u0) || std::isnan(u1)) {
    y = std::nan("");
  } else {
    d0 = std::fabs(u0);
    d1 = std::fabs(u1);
    if (std::isinf(u1)) {
      if (d0 == 1.0) {
        y = 1.0;
      } else if (d0 > 1.0) {
        if (u1 > 0.0) {
          y = std::numeric_limits<double>::infinity();
        } else {
          y = 0.0;
        }
      } else if (u1 > 0.0) {
        y = 0.0;
      } else {
        y = std::numeric_limits<double>::infinity();
      }
    } else if (d1 == 0.0) {
      y = 1.0;
    } else if (d1 == 1.0) {
      if (u1 > 0.0) {
        y = u0;
      } else {
        y = 1.0 / u0;
      }
    } else if (u1 == 2.0) {
      y = u0 * u0;
    } else if ((u1 == 0.5) && (u0 >= 0.0)) {
      y = std::sqrt(u0);
    } else if ((u0 < 0.0) && (u1 > std::floor(u1))) {
      y = std::nan("");
    } else {
      y = pow(u0, u1);
    }
  }

  return y;
}