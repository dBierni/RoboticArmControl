#include "MPC.hpp"

#include <algorithm>
#include <iostream>
#include <stdexcept>
namespace {} // namespace
Eigen::Vector2d MPC::clampDeviation(const Eigen::Vector2d &deltaTorque) const {
  Eigen::Vector2d result;

  for (int joint = 0; joint < 2; ++joint) {
    const double minimumDeviation = u_min_ - u_operating_(joint);

    const double maximumDeviation = u_max_ - u_operating_(joint);

    result(joint) =
        std::clamp(deltaTorque(joint), minimumDeviation, maximumDeviation);
  }

  return result;
}
void MPC::printCostBreakdown(const Eigen::Vector4d &x0,
                             const std::vector<Eigen::Vector2d> &U) const {
  const std::vector<Eigen::Vector4d> X = rollout(x0, U);

  double totalStateCost = 0.0;
  double totalInputCost = 0.0;

  std::cout << "\nCost breakdown:\n";

  for (int k = 0; k < horizon_; ++k) {
    const std::size_t index = static_cast<std::size_t>(k);

    const Eigen::Vector4d trackingError = X[index] - x_ref_;

    const Eigen::Vector2d controlError = clamp(U[index]) - u_ref_;

    const double stateCost = trackingError.dot(Q_ * trackingError);

    const double inputCost = controlError.dot(R_ * controlError);

    totalStateCost += stateCost;
    totalInputCost += inputCost;

    std::cout << "k=" << k << ", state cost=" << stateCost
              << ", input cost=" << inputCost << '\n';
  }

  const Eigen::Vector4d terminalError = X.back() - x_ref_;

  const double terminalCost = terminalError.dot(Q_ * terminalError);

  std::cout << "terminal cost=" << terminalCost << '\n'
            << "total state cost=" << totalStateCost << '\n'
            << "total input cost=" << totalInputCost << '\n'
            << "total cost=" << totalStateCost + totalInputCost + terminalCost
            << '\n';
}
MPC::MPC(const Eigen::Matrix4d &Q, const Eigen::Matrix2d &R,
         const Eigen::Vector4d &x_ref, const Eigen::Vector2d &u_ref,
         int horizon, double u_min, double u_max)
    : Ad_(Eigen::Matrix4d::Identity()),
      Bd_(Eigen::Matrix<double, 4, 2>::Zero()),
      affine_offset_(Eigen::Vector4d::Zero()), x_ref_(x_ref),
      // x_operating_(x_ref),
      u_operating_(Eigen::Vector2d::Zero()), u_ref_(u_ref), Q_(Q), R_(R),
      horizon_(horizon), u_min_(u_min), u_max_(u_max),
      model_initialized_(false),
      U_(static_cast<std::size_t>(horizon), Eigen::Vector2d::Zero()) {
  if (horizon_ <= 0) {
    throw std::invalid_argument("MPC horizon must be positive");
  }

  if (u_min_ >= u_max_) {
    throw std::invalid_argument(
        "MPC minimum input must be smaller than maximum input");
  }
}

void MPC::setModel(const Eigen::Matrix4d &Ad,const Eigen::Matrix<double, 4, 2> &Bd,const Eigen::Vector4d &affine_offset, const Eigen::Vector2d &u_operating) {
  Ad_ = Ad;
  Bd_ = Bd;
  affine_offset_ = affine_offset;
  u_operating_ = u_operating;

  std::fill(U_.begin(), U_.end(), Eigen::Vector2d::Zero());
  model_initialized_ = true;
}
Eigen::Vector2d MPC::clamp(const Eigen::Vector2d &u) const {
  Eigen::Vector2d result;

  result(0) = std::clamp(u(0), u_min_, u_max_);
  result(1) = std::clamp(u(1), u_min_, u_max_);

  return result;
}

std::vector<Eigen::Vector4d>MPC::rollout(const Eigen::Vector4d &x0, const std::vector<Eigen::Vector2d> &U) const {
  if (!model_initialized_) {
    throw std::runtime_error("MPC model has not been initialized");
  }

  std::vector<Eigen::Vector4d> X;
  X.reserve(static_cast<std::size_t>(horizon_ + 1));

  Eigen::Vector4d x = x0;
  X.push_back(x);

  for (int k = 0; k < horizon_; ++k) {
    const Eigen::Vector2d u = clamp(U[static_cast<std::size_t>(k)]);
    const std::size_t index = static_cast<std::size_t>(k);

    // const Eigen::Vector4d dx = x - x_operating_;
    // const Eigen::Vector2d du = u - u_operating_;

    // x = Ad_ * x + Bd_ * u + affine_offset_;
    const Eigen::Vector2d deltaTorque = U[index];
    const Eigen::Vector2d torque = clamp(u_operating_ + deltaTorque);

    x = Ad_ * x + Bd_ * torque + affine_offset_;

    X.push_back(x);
  }

  return X;
}

double MPC::computeCost(const Eigen::Vector4d &x0, const std::vector<Eigen::Vector2d> &U) const {
  const std::vector<Eigen::Vector4d> X = rollout(x0, U);

  double cost = 0.0;

  for (int k = 0; k < horizon_; ++k) {
    const std::size_t index = static_cast<std::size_t>(k);

    const Eigen::Vector4d trackingError = X[index] - x_ref_;

    const Eigen::Vector2d controlError = U[index];

    cost += trackingError.dot(Q_ * trackingError);
    cost += controlError.dot(R_ * controlError);
  }

  const Eigen::Vector4d terminalError = X.back() - x_ref_;
  cost += terminalError.dot(Q_ * terminalError);

  return cost;
}
Eigen::Vector2d MPC::solve(const Eigen::Vector4d& x0,int iterations,double alpha) {
  if (!model_initialized_) {
    throw std::runtime_error(
        "MPC model has not been initialized");
  }

  if (iterations <= 0) {
    throw std::invalid_argument(
        "MPC iterations must be positive");
  }

  if (alpha <= 0.0) {
    throw std::invalid_argument(
        "MPC alpha must be positive");
  }

  for (int iter = 0; iter < iterations; ++iter) {
    const std::vector<Eigen::Vector4d> X = rollout(x0, U_);

    std::vector<Eigen::Vector4d> lambda( static_cast<std::size_t>(horizon_ + 1), Eigen::Vector4d::Zero());

    lambda[static_cast<std::size_t>(horizon_)] = 2.0 * Q_ * (X.back() - x_ref_);

    for (int k = horizon_ - 1; k >= 0; --k) {
      const std::size_t index = static_cast<std::size_t>(k);

      const Eigen::Vector4d trackingError = X[index] - x_ref_;

      lambda[index] =2.0 * Q_ * trackingError + Ad_.transpose() * lambda[index + 1];
    }

    std::vector<Eigen::Vector2d> gradient(static_cast<std::size_t>(horizon_),Eigen::Vector2d::Zero());

    for (int k = 0; k < horizon_; ++k) {
      const std::size_t index = static_cast<std::size_t>(k);

      gradient[index] =2.0 * R_ * U_[index] + Bd_.transpose() * lambda[index + 1];
    }

    for (int k = 0; k < horizon_; ++k) {
      const std::size_t index = static_cast<std::size_t>(k);

      U_[index] -= alpha * gradient[index];
      U_[index] = clampDeviation(U_[index]);
    }
  }

  const Eigen::Vector2d deltaTorque = U_.front();

  return clamp(u_operating_ + deltaTorque);
}