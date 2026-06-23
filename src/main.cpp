#include <fstream>
#include <iostream>

#include "TwoLinkArm.hpp"

Eigen::Vector4d rk4Step(const TwoLinkArm& arm,const Eigen::Vector4d& state,const Eigen::Vector2d& tau, double dt) {
  Eigen::Vector4d k1 = arm.dynamics(state, tau);
  Eigen::Vector4d k2 = arm.dynamics(state + 0.5 * dt * k1, tau);
  Eigen::Vector4d k3 = arm.dynamics(state + 0.5 * dt * k2, tau);
  Eigen::Vector4d k4 = arm.dynamics(state + dt * k3, tau);

  return state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

int main() {
  TwoLinkArm arm(
      1.0,   // l1
      0.8,   // l2
      1.0,   // m1
      0.8,   // m2
      9.81   // gravity
  );

  const double dt = 0.001;
  const double T = 5.0;
  const int steps = static_cast<int>(T / dt);

  Eigen::Vector4d state;
  state << 1.0, -0.5, 0.0, 0.0;

  Eigen::Vector2d tau;
  tau << 0.0, 0.0;

  std::ofstream log("../data/simulation.csv");

  if (!log.is_open()) {
    std::cerr << "ERROR: could not open ../data/simulation.csv\n";
    return 1;
  }

  log << "t,q1,q2,dq1,dq2,x,y,tau1,tau2\n";

  for (int i = 0; i < steps; ++i) {
    const double t = i * dt;

    Eigen::Vector2d q;
    q << state(0), state(1);

    Eigen::Vector2d dq;
    dq << state(2), state(3);

    Eigen::Vector2d q_des;
    q_des << 0.5, 0.5;

    Eigen::Vector2d dq_des;
    dq_des << 0.0, 0.0;

    Eigen::Vector2d Kp;
    Kp << 40.0, 25.0;

    Eigen::Vector2d Kd;
    Kd << 8.0, 5.0;

    Eigen::Vector2d e = q_des - q;
    Eigen::Vector2d de = dq_des - dq;

    tau = Kp.cwiseProduct(e) + Kd.cwiseProduct(de) + arm.gravity(q);
    Eigen::Vector2d ee = arm.forwardKinematics(q);

    log << t << "," << state(0) << "," << state(1) << "," << state(2) << ","
        << state(3) << "," << ee(0) << "," << ee(1) << "," << tau(0) << ","
        << tau(1) << "\n";

    state = rk4Step(arm, state, tau, dt);
  }

  log.close();

  std::cout << "Wrote ../data/simulation.csv\n";

  return 0;
}