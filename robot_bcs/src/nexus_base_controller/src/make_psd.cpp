#include "make_psd.h"

bool is_pd(const Eigen::MatrixXd &B)
{
    Eigen::LLT<Eigen::MatrixXd> lltOfB(B); // compute the Cholesky decomposition of C
    return (lltOfB.info() != Eigen::NumericalIssue);
}

Eigen::MatrixXd nearest_pd(const Eigen::MatrixXd &A)
{
    Eigen::MatrixXd B(A.rows(), A.cols());
    B = (A + A.transpose()) / 2.0;
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(B, Eigen::ComputeFullU | Eigen::ComputeFullV);

    Eigen::MatrixXd H(B.rows(), B.cols());
    H = svd.matrixV().transpose() * svd.singularValues().asDiagonal() * svd.matrixV();

    Eigen::MatrixXd A2(B.rows(), B.cols());
    A2 = (B + H) / 2.0;

    Eigen::MatrixXd A3(A2.rows(), A2.cols());
    A3 = (A2 + A2.transpose()) / 2.0;

    if (is_pd(A3))
    {
        return A3;
    }

    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(A.rows(), A.cols());
    double k = 1;

    while ((!is_pd(A3)))
    {
        Eigen::EigenSolver<Eigen::MatrixXd> es(A3, false);
        double mineig = es.eigenvalues().real().minCoeff();
        A3 += I * (-mineig * pow(k, 2) + std::numeric_limits<double>::epsilon());
    }

    return A3;
}
