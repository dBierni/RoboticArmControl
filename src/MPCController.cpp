#include "MPCController.hpp"

#include <utility>
#include <iostream>
#include "Linearizer.hpp"
#include <chrono>
namespace {
Eigen::Vector4d rk4Step(const TwoLinkArm &arm, const Eigen::Vector4d &state,
                        const Eigen::Vector2d &tau, double dt) {
  const Eigen::Vector4d k1 = arm.dynamics(state, tau);
  const Eigen::Vector4d k2 = arm.dynamics(state + 0.5 * dt * k1, tau);
  const Eigen::Vector4d k3 = arm.dynamics(state + 0.5 * dt * k2, tau);
  const Eigen::Vector4d k4 = arm.dynamics(state + dt * k3, tau);

  return state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}
}
MPCController::MPCController(const TwoLinkArm &arm, MPC mpc, double model_dt, int update_steps, int iterations, double alpha)
    : arm_(arm), mpc_(std::move(mpc)), model_dt_(model_dt),
      update_steps_(update_steps), iterations_(iterations), alpha_(alpha),
      counter_(0), last_tau_(Eigen::Vector2d::Zero()) {}

Eigen::Vector2d MPCController::compute(const Eigen::Vector4d &state) {
  if (counter_ % update_steps_ == 0) {
    const Eigen::Vector2d q = state.head<2>();

    const Eigen::Vector2d u_operating = arm_.gravity(q);

    Eigen::Matrix4d A;
    Eigen::Matrix<double, 4, 2> B;

    Linearizer::compute(arm_, state, u_operating, A, B);

    const Eigen::Matrix4d Ad = Eigen::Matrix4d::Identity() + model_dt_ * A;
    const Eigen::Matrix<double, 4, 2> Bd = model_dt_ * B;
    const Eigen::Vector4d f_operating = arm_.dynamics(state, u_operating);
    const Eigen::Vector4d x_next_operating = state + model_dt_ * f_operating;
    const Eigen::Vector4d affine_offset =x_next_operating - Ad * state - Bd * u_operating;

    mpc_.setModel(Ad, Bd, affine_offset, u_operating);

    const auto start = std::chrono::high_resolution_clock::now();

    last_tau_ = mpc_.solve(state, iterations_, alpha_);

    const auto end = std::chrono::high_resolution_clock::now();

    std::cout << "solve time = "<< std::chrono::duration<double, std::milli>(end - start).count() << " ms\n";// std::cout << "Current state: " << state.transpose() << '\n';
    // std::cout << "--------------------------------\n";
    //
    // std::cout << "State:        " << state.transpose() << '\n';
    // std::cout << "u_operating:  " << u_operating.transpose() << '\n';
    // std::cout << "u0 (MPC):     " << last_tau_.transpose() << '\n';
    }

  ++counter_;
  return last_tau_;
}