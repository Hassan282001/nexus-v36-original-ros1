#include "fastslam_functions.h"
#include "jacobian.h"
#include "math_functions.h"

void feature_update(Particle &particle, const VectorXd &z, const int idf, const MatrixXd &R, int16_t class_name, const double &u, const double &v_, bool twod_mode)
{
    // Having selected a new pose from the proposal distribution,
    //   this pose is assumed perfect and each feature update maybe
    //   computed independently and without pose uncertainty
    VectorXd xf(particle.lms().get_landmark_by_index(idf)->xf()); // updated EKF means
    MatrixXd Pf(particle.lms().get_landmark_by_index(idf)->Pf()); // updated EKF covariances

    VectorXd v = z - particle.lms().get_landmark_by_index(idf)->Zp();

    KF_cholesky_update(xf, Pf, v, R, particle.Hf());

    particle.lms().get_landmark_by_index(idf)->setXf(xf);
    particle.lms().get_landmark_by_index(idf)->setPf(Pf);
    particle.lms().get_landmark_by_index(idf)->u = u;
    particle.lms().get_landmark_by_index(idf)->v = v_;
    particle.lms().get_landmark_by_index(idf)->class_name = class_name;
}
