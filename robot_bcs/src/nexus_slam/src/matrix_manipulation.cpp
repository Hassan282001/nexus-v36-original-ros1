#include "matrix_manipulation.h"

void remove_row(Eigen::MatrixXd &matrix, unsigned int rowToRemove)
{
    unsigned int numRows = matrix.rows() - 1;
    unsigned int numCols = matrix.cols();

    if (rowToRemove < numRows)
        matrix.block(rowToRemove, 0, numRows - rowToRemove, numCols) = matrix.block(rowToRemove + 1, 0, numRows - rowToRemove, numCols);

    matrix.conservativeResize(numRows, numCols);
}

void remove_column(Eigen::MatrixXd &matrix, unsigned int colToRemove)
{
    unsigned int numRows = matrix.rows();
    unsigned int numCols = matrix.cols() - 1;

    if (colToRemove < numCols)
        matrix.block(0, colToRemove, numRows, numCols - colToRemove) = matrix.block(0, colToRemove + 1, numRows, numCols - colToRemove);

    matrix.conservativeResize(numRows, numCols);
}

void populate_covariance_from_message(Eigen::MatrixXd &Q, const std::vector<double> &cov_in)
{
    assert(cov_in.size());
    Q = Eigen::MatrixXd::Zero(3, 3);
    Q(0, 0) = cov_in[0];
    Q(0, 1) = cov_in[1];
    Q(0, 2) = cov_in[2];
    Q(1, 0) = cov_in[3];
    Q(1, 1) = cov_in[4];
    Q(1, 2) = cov_in[5];
    Q(2, 0) = cov_in[6];
    Q(2, 1) = cov_in[7];
    Q(2, 2) = cov_in[8];
}