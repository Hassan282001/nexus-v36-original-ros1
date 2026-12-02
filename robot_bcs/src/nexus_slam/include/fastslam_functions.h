#ifndef FASTSLAM_FUNCTIONS_H_
#define FASTSLAM_FUNCTIONS_H_

#include "particle.h"

void feature_update(Particle &particle, const VectorXd &z, const int idf, const MatrixXd &R, int16_t, const double &u, const double &v, bool twod_mode);

#endif
