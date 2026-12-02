#include "math_functions.h"

void KF_cholesky_update(VectorXd &x, MatrixXd &P, const VectorXd &v, const MatrixXd &R, const MatrixXd &H)
{

    MatrixXd PHt = P * H.transpose();
    MatrixXd S = H * PHt + R;

    // FIXME: why use conjugate()?
    S = (S + S.transpose()) * 0.5; // make symmetric
    MatrixXd SChol = S.llt().matrixU();
    // SChol.transpose();
    // SChol.conjugate();

    MatrixXd SCholInv = SChol.inverse(); // tri matrix
    MatrixXd W1 = PHt * SCholInv;
    MatrixXd W = W1 * SCholInv.transpose();

    x = x + W * v;
    P = P - W1 * W1.transpose();
}

// http://moby.ihme.washington.edu/bradbell/mat2cpp/randn.cpp.xml
MatrixXd nRandMat::randn(int m, int n)
{
    //    srand((unsigned int)time(NULL));

    // use formula 30.3 of Statistical Distributions (3rd ed)
    // Merran Evans, Nicholas Hastings, and Brian Peacock
    int urows = m * n + 1;
    VectorXd u(urows);

    // u is a random matrix
#if 1
    for (int r = 0; r < urows; r++)
    {
        // FIXME: better way?
        u(r) = std::rand() * 1.0 / RAND_MAX;
    }
#else
    u = ((VectorXd::Random(urows).array() + 1.0) / 2.0).matrix();
#endif

    MatrixXd x(m, n);

    int i, j, k;
    double square, amp, angle;

    k = 0;
    for (i = 0; i < m; i++)
    {
        for (j = 0; j < n; j++)
        {
            if (k % 2 == 0)
            {
                square = -2.0 * std::log(u(k));
                if (square < 0.)
                    square = 0.;
                amp = sqrt(square);
                angle = 2.0 * M_PI * u(k + 1);
                x(i, j) = amp * std::sin(angle);
            }
            else
            {
                x(i, j) = amp * std::cos(angle);
            }

            k++;
        }
    }

    return x;
}

MatrixXd nRandMat::rand(int m, int n)
{
    //    srand((unsigned int)time(NULL));

    MatrixXd x(m, n);
    int i, j;
    double rand_max = double(RAND_MAX);

    for (i = 0; i < m; i++)
    {
        for (j = 0; j < n; j++)
            x(i, j) = double(std::rand()) / rand_max;
    }
    return x;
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
                         double &gx, double &gy, double &gz)
{

    const double t2 = r_q * x_q;
    const double t3 = r_q * y_q;
    const double t4 = r_q * z_q;
    const double t5 = -x_q * x_q;
    const double t6 = x_q * y_q;
    const double t7 = x_q * z_q;
    const double t8 = -y_q * y_q;
    const double t9 = y_q * z_q;
    const double t10 = -z_q * z_q;

    gx = 2 * ((t8 + t10) * lx + (t6 - t4) * ly + (t3 + t7) * lz) + lx;
    gy = 2 * ((t4 + t6) * lx + (t5 + t10) * ly + (t9 - t2) * lz) + ly;
    gz = 2 * ((t7 - t3) * lx + (t2 + t9) * ly + (t5 + t8) * lz) + lz;

    gx += x;
    gy += y;
    gz += z;
}

VectorXd multivariate_gauss(const VectorXd &x, const MatrixXd &P, int n)
{
    int len = x.size();

    // choleksy decomposition
    MatrixXd S = P.llt().matrixL();
    MatrixXd X = nRandMat::randn(len, n);

    return S * X + x;
}

double gauss_evaluate(VectorXd &v, MatrixXd &S, int logflag)
{
    int D = v.size();
    MatrixXd Sc = S.llt().matrixL();

    // normalised innovation
    VectorXd nin = Sc.jacobiSvd(ComputeThinU | ComputeThinV).solve(v);

    int s;

    double E = 0;
    for (s = 0; s < nin.size(); s++)
    {
        nin(s) = pow(nin(s), 2);
        E += nin(s);
    }
    E = -0.5 * E;
    // Note: above is a fast way to compute sets of inner-products

    unsigned i;
    double C, w;
    unsigned m = std::min(Sc.rows(), Sc.cols());

    if (logflag != 1)
    {
        double prod = 1;
        for (i = 0; i < m; i++)
        {
            prod = prod * Sc(i, i); // multiply the diagonals
        }
        C = pow((2.0 * M_PI), (D / 2.0)) * prod; // normalizing term(makes Gaussian hyper volume =1
        w = exp(E) / C;                          // likelihood
    }
    else
    {
        double sum = 0;
        for (i = 0; i < m; i++)
        {
            sum += log(Sc(i, i));
        }
        C = 0.5 * D * log(2.0 * M_PI) + sum; // log of normalising term
        w = E - C;                           // log-likelihood
    }
    return w;
}

double pi_to_pi(double phi)
{

    // Normalize phi to be between -pi and pi
    while (phi > M_PI)
    {
        phi = phi - 2.0 * M_PI;
    }

    while (phi < -M_PI)
    {
        phi = phi + 2.0 * M_PI;
    }

    return phi;
}
