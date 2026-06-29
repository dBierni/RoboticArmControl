
#pragma once

#include <Eigen/Dense>

class TwoLinkArm;

class Linearizer {
public:
  static void compute(const TwoLinkArm &arm, const Eigen::Vector4d &x_eq,const Eigen::Vector2d &u_eq,
    Eigen::Matrix4d &A, Eigen::Matrix<double, 4, 2> &B, double eps = 1e-6);
};