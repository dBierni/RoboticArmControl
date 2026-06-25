#pragma once

#include <Eigen/Dense>

class Controller {
public:
  virtual ~Controller() = default;

  virtual Eigen::Vector2d compute(const Eigen::Vector4d &state) = 0;
}; //

