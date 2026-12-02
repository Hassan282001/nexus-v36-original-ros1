#include <iostream>
#include <random>
#include <chrono>
#include <assert.h>
#include "modern_robotics/modern_robotics.h"
#include "gtest/gtest.h"
#include "random_utility.hpp"
using namespace nexus_utility;

using namespace Eigen;
using namespace mr;

MatrixXd getTransformation(const Vector3d &translation, const Vector3d &rotation)
{
    Matrix3d R = mr::MatrixExp3(mr::VecToso3(rotation));
    return mr::RpToTrans(R, translation);
}

Matrix4d getDestinationTransform(const Vector3d &vb, const Vector3d &wb, const Matrix4d &T1, double dt)
{
    VectorXd v_b(6);
    v_b << wb(0), wb(1), wb(2), vb(0), vb(1), vb(2);
    Matrix4d T_dest = T1 * mr::MatrixExp6(mr::VecTose3(v_b * dt));
    return T_dest;
}

void compareMatrix(const MatrixXd &m1, const MatrixXd &m2)
{
    assert(m1.size() == m2.size());
    for (size_t i = 0; i < m1.cols(); i++)
    {
        for (size_t j = 0; j < m1.rows(); j++)
        {
            ASSERT_NEAR(m1(j, i), m2(j, i), 1e-5);
        }
    }
}

void compareVector(const VectorXd &v1, const VectorXd &v2)
{
    assert(v1.size() == v2.size());
    for (size_t i = 0; i < v1.size(); i++)
    {
        ASSERT_NEAR(v1(i), v2(i), 1e-5);
    }
}
