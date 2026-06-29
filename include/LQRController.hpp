#pragma once

#include "Controller.hpp"

#include <Eigen/Dense>

class LQRController : public Controller {
public:
  LQRController(const Eigen::Vector4d& x_ref,const Eigen::Vector2d& u_eq, const Eigen::Matrix<double, 2, 4>& K);

  Eigen::Vector2d compute(const Eigen::Vector4d& state) override;

private:
  Eigen::Vector4d x_ref_;
  Eigen::Vector2d u_eq_;
  Eigen::Matrix<double, 2, 4> K_;
};