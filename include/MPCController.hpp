#pragma once

#include <Eigen/Dense>

#include "Controller.hpp"
#include "MPC.hpp"
#include "TwoLinkArm.hpp"

class MPCController : public Controller {
public:
  MPCController(const TwoLinkArm& arm, MPC mpc, double model_dt, int update_steps, int iterations, double alpha);

  Eigen::Vector2d compute(const Eigen::Vector4d& state) override;

private:
  const TwoLinkArm& arm_;
  MPC mpc_;

  double model_dt_;
  int update_steps_;
  int iterations_;
  double alpha_;
  int counter_;

  Eigen::Vector2d last_tau_;
};