#include "TwoLinkArm.hpp"

#include <cmath>

TwoLinkArm::TwoLinkArm(double l1, double l2, double m1, double m2, double g)
    : l1_(l1), l2_(l2), m1_(m1), m2_(m2), g_(g)
{
}

Eigen::Vector2d TwoLinkArm::forwardKinematics(const Eigen::Vector2d& q) const {
  const double q1 = q(0);
  const double q2 = q(1);

  const double x = l1_ * std::cos(q1) + l2_ * std::cos(q1 + q2);
  const double y = l1_ * std::sin(q1) + l2_ * std::sin(q1 + q2);

  return Eigen::Vector2d(x, y);
}

Eigen::Vector4d TwoLinkArm::dynamics(const Eigen::Vector4d& state, const Eigen::Vector2d& tau) const {
  const double q1 = state(0);
  const double q2 = state(1);
  const double dq1 = state(2);
  const double dq2 = state(3);

  const double lc1 = 0.5 * l1_;
  const double lc2 = 0.5 * l2_;

  const double I1 = m1_ * l1_ * l1_ / 12.0;
  const double I2 = m2_ * l2_ * l2_ / 12.0;

  const double c2 = std::cos(q2);
  const double s2 = std::sin(q2);

  Eigen::Matrix2d M;
  M(0, 0) = I1 + I2 + m1_ * lc1 * lc1 + m2_ * (l1_ * l1_ + lc2 * lc2 + 2.0 * l1_ * lc2 * c2);
  M(0, 1) = I2 + m2_ * (lc2 * lc2 + l1_ * lc2 * c2);
  M(1, 0) = M(0, 1);
  M(1, 1) = I2 + m2_ * lc2 * lc2;

  Eigen::Vector2d C;
  C(0) = -m2_ * l1_ * lc2 * s2 * (2.0 * dq1 * dq2 + dq2 * dq2);
  C(1) =  m2_ * l1_ * lc2 * s2 * dq1 * dq1;

  Eigen::Vector2d q;
  q << q1, q2;
  Eigen::Vector2d G = gravity(q);

  Eigen::Vector2d ddq = M.inverse() * (tau - C - G);

  Eigen::Vector4d state_dot;
  state_dot << dq1, dq2, ddq(0), ddq(1);

  return state_dot;
}
Eigen::Vector2d TwoLinkArm::gravity(const Eigen::Vector2d &q) const {
  const double q1 = q(0);
  const double q2 = q(1);

  const double lc1 = 0.5 * l1_;
  const double lc2 = 0.5 * l2_;

  Eigen::Vector2d G;

  G(0) = (m1_ * lc1 + m2_ * l1_) * g_ * std::cos(q1) +
         m2_ * lc2 * g_ * std::cos(q1 + q2);

  G(1) = m2_ * lc2 * g_ * std::cos(q1 + q2);

  return G;
}
double TwoLinkArm::l1() const { return l1_; }

double TwoLinkArm::l2() const { return l2_; }