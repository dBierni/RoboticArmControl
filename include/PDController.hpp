#pragma once

#include "Controller.hpp"
#include "TwoLinkArm.hpp"

class PDController : public Controller {
public:
  PDController(const TwoLinkArm& arm, const Eigen::Vector2d& q_ref,const Eigen::Vector2d& kp,const Eigen::Vector2d& kd);

  Eigen::Vector2d compute(const Eigen::Vector4d& state) override;

private:
  const TwoLinkArm& arm_;

  Eigen::Vector2d q_ref_;
  Eigen::Vector2d kp_;
  Eigen::Vector2d kd_;
};