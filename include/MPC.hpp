#pragma once

#include <Eigen/Dense>

#include <vector>

class MPC {
public:
  MPC(const Eigen::Matrix4d& Q, const Eigen::Matrix2d& R, const Eigen::Vector4d& x_ref, const Eigen::Vector2d& u_ref, int horizon, double u_min, double u_max);

  void setModel(const Eigen::Matrix4d &Ad, const Eigen::Matrix<double, 4, 2> &Bd, const Eigen::Vector4d &affine_offset, const Eigen::Vector2d &initial_torque);

  Eigen::Vector2d solve(const Eigen::Vector4d &x0, int iterations, double alpha);

private:
  Eigen::Vector2d clamp(const Eigen::Vector2d &u) const;

  std::vector<Eigen::Vector4d> rollout(const Eigen::Vector4d& x0, const std::vector<Eigen::Vector2d>& U) const;

  double computeCost(const Eigen::Vector4d& x0, const std::vector<Eigen::Vector2d>& U) const;

  // Current local discrete model
  Eigen::Matrix4d Ad_;
  Eigen::Matrix<double, 4, 2> Bd_;
  Eigen::Vector4d affine_offset_;

  // Desired state used in the cost
  Eigen::Vector4d x_ref_;
  Eigen::Vector2d u_ref_;

  Eigen::Vector2d u_operating_;

  Eigen::Matrix4d Q_;
  Eigen::Matrix2d R_;

  int horizon_;
  double u_min_;
  double u_max_;

  bool model_initialized_;

  std::vector<Eigen::Vector2d> U_;
  void printCostBreakdown(const Eigen::Vector4d &x0, const std::vector<Eigen::Vector2d> &U) const;
  Eigen::Vector2d clampDeviation(const Eigen::Vector2d &deltaTorque) const;
};