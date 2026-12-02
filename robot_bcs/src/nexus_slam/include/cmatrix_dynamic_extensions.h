#pragma once

#include <vector>
#include <mrpt/math/CMatrixDynamic.h>

/** Get a submatrix from a square matrix, by collecting the elements
 * M(idxs,idxs), where idxs is a sequence
 * {block_indices(i):block_indices(i)+block_size-1} for all "i" up to the size
 * of block_indices.
 *  A perfect application of this method is in extracting covariance matrices
 * of a subset of variables from the full covariance matrix.
 * \sa extractSubmatrix, extractSubmatrixSymmetrical
 */
template <class T, class MATRIX>
void extractSubmatrixSymmetricalBlocks(const T &mat, const size_t block_size, const std::vector<size_t> &block_indices, MATRIX &out)
{
    if (block_size < 1)
    {
        throw std::runtime_error("extractSubmatrixSymmetricalBlocks: block_size must be >=1");
    }

    if (mat.cols() != mat.rows())
    {
        throw std::runtime_error("extractSubmatrixSymmetricalBlocks: Matrix is not square.");
    }

    const size_t N = block_indices.size();
    const size_t nrows_out = N * block_size;
    out.resize(nrows_out, nrows_out);

    if (!N)
        return; // Done

    for (size_t dst_row_blk = 0; dst_row_blk < N; ++dst_row_blk)
    {
        for (size_t dst_col_blk = 0; dst_col_blk < N; ++dst_col_blk)
        {
#if defined(_DEBUG)
            if (block_indices[dst_col_blk] * block_size + block_size - 1 >= size_t(mat.cols()))
                throw std::runtime_error("extractSubmatrixSymmetricalBlocks: Indices out of range!");
#endif
            out.block(dst_row_blk * block_size, dst_col_blk * block_size, block_size, block_size) =
                mat.derived().block(block_indices[dst_row_blk] * block_size,
                                    block_indices[dst_col_blk] * block_size, block_size,
                                    block_size);
        }
    }
}

bool isIdentity(const mrpt::math::CMatrixDouble &matrix, double scalar);
