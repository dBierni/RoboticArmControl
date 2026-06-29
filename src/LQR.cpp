#include "LQR.hpp"

Eigen::Matrix<double, 2, 4> LQR::solveDiscreteARE(const Eigen::Matrix4d& A,const Eigen::Matrix<double, 4, 2>& B,
    const Eigen::Matrix4d& Q,const Eigen::Matrix2d& R,int max_iterations,double tolerance) {
  Eigen::Matrix4d P = Q;

  for (int i = 0; i < max_iterations; ++i) {
    const Eigen::Matrix2d S = R + B.transpose() * P * B;

    const Eigen::Matrix4d P_next = A.transpose() * P * A - A.transpose() * P * B * S.inverse() * B.transpose() * P * A + Q;

    if ((P_next - P).norm() < tolerance) {
      P = P_next;
      break;
    }

    P = P_next;
  }

  const Eigen::Matrix2d S = R + B.transpose() * P * B;

  return S.inverse() * B.transpose() * P * A;
}