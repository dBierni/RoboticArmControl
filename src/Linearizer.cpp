#include "Linearizer.hpp"
#include "TwoLinkArm.hpp"

void Linearizer::compute(const TwoLinkArm& arm, const Eigen::Vector4d& x_eq, const Eigen::Vector2d& u_eq,
    Eigen::Matrix4d& A, Eigen::Matrix<double, 4, 2>& B, double eps) {
  A.setZero();
  B.setZero();

  const Eigen::Vector4d f0 = arm.dynamics(x_eq, u_eq);

  for (int i = 0; i < 4; ++i) {
    Eigen::Vector4d x_perturbed = x_eq;
    x_perturbed(i) += eps;

    const Eigen::Vector4d f_perturbed = arm.dynamics(x_perturbed, u_eq);

    A.col(i) = (f_perturbed - f0) / eps;
  }

  for (int i = 0; i < 2; ++i) {
    Eigen::Vector2d u_perturbed = u_eq;
    u_perturbed(i) += eps;

    const Eigen::Vector4d f_perturbed = arm.dynamics(x_eq, u_perturbed);

    B.col(i) = (f_perturbed - f0) / eps;
  }
}