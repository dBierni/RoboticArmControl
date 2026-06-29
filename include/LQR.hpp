#pragma once

#include <Eigen/Dense>

class LQR {
public:
  static Eigen::Matrix<double, 2, 4> solveDiscreteARE(const Eigen::Matrix4d& A,const Eigen::Matrix<double, 4, 2>& B,const Eigen::Matrix4d& Q,
      const Eigen::Matrix2d& R, int max_iterations = 1000, double tolerance = 1e-9);
};