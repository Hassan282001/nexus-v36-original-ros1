#ifndef MATRIX_MANIPULATION_H_
#define MATRIX_MANIPULATION_H_

#include "mrpt_includes.h"

void remove_row(Eigen::MatrixXd &matrix, unsigned int rowToRemove);
void remove_column(Eigen::MatrixXd &matrix, unsigned int colToRemove);
void populate_covariance_from_message(Eigen::MatrixXd &Q, const std::vector<double> &cov_in);

#endif