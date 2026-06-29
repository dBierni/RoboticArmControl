#include "LQRController.hpp"

LQRController::LQRController(const Eigen::Vector4d& x_ref,const Eigen::Vector2d& u_eq, const Eigen::Matrix<double, 2, 4>& K)
    : x_ref_(x_ref),
      u_eq_(u_eq),
      K_(K)
{}

Eigen::Vector2d LQRController::compute(const Eigen::Vector4d& state) {
  return u_eq_ - K_ * (state - x_ref_);
}