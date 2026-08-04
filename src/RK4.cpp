#include "RK4.hpp"

#include "TwoLinkArm.hpp"

Eigen::Vector4d rk4Step(const TwoLinkArm& arm, const Eigen::Vector4d& state, const Eigen::Vector2d& torque, double dt) {

  const Eigen::Vector4d k1 = arm.dynamics(state, torque);
  const Eigen::Vector4d k2 = arm.dynamics(state + 0.5 * dt * k1, torque);
  const Eigen::Vector4d k3 = arm.dynamics(state + 0.5 * dt * k2, torque);
  const Eigen::Vector4d k4 = arm.dynamics(state + dt * k3, torque);

  return state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}