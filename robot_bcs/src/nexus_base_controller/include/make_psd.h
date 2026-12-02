#include <eigen3/Eigen/Dense>

bool is_pd(const Eigen::MatrixXd &B);
Eigen::MatrixXd nearest_pd(const Eigen::MatrixXd &A);