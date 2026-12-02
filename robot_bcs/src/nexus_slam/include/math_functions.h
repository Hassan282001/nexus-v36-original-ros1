#ifndef MATH_FUNCTIONS_H_
#define MATH_FUNCTIONS_H_

#include "mrpt_includes.h"

void KF_cholesky_update(VectorXd &x, MatrixXd &Sf, const VectorXd &v, const MatrixXd &R, const MatrixXd &H);

namespace nRandMat
{
    MatrixXd randn(int m, int n);
    MatrixXd rand(int m, int n);
}

void transform_to_global(const double &lx,
                         const double &ly,
                         const double &lz,
                         const double &x,
                         const double &y,
                         const double &z,
                         const double &x_q,
                         const double &y_q,
                         const double &z_q,
                         const double &r_q,
                         double &gx, double &gy, double &gz);
VectorXd multivariate_gauss(const VectorXd &x, const MatrixXd &P, int n);
double pi_to_pi(double phi);

double gauss_evaluate(VectorXd &v, MatrixXd &S, int logflag);
#endif