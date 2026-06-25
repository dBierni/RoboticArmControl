#include "PDController.hpp"

PDController::PDController(const TwoLinkArm& arm, const Eigen::Vector2d& q_ref, const Eigen::Vector2d& kp,const Eigen::Vector2d& kd)
    : arm_(arm),
      q_ref_(q_ref),
      kp_(kp),
      kd_(kd)
{}

Eigen::Vector2d PDController::compute(const Eigen::Vector4d& state) {
  Eigen::Vector2d q;
  q << state(0), state(1);

  Eigen::Vector2d dq;
  dq << state(2), state(3);

  Eigen::Vector2d dq_ref;
  dq_ref << 0.0, 0.0;

  Eigen::Vector2d e = q_ref_ - q;
  Eigen::Vector2d de = dq_ref - dq;

  return kp_.cwiseProduct(e) + kd_.cwiseProduct(de) + arm_.gravity(q);
}