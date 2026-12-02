//
// Created by nexus on 26/07/22.
//

#include "cmatrix_dynamic_extensions.h"

bool isIdentity(const mrpt::math::CMatrixDouble &matrix, double scalar)
{
    auto norm = mrpt::math::CMatrixDouble(matrix - matrix.Identity()).norm_inf();
    return norm < scalar;
}