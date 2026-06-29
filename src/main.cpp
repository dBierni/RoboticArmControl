#include <Eigen/Dense>

#include <fstream>
#include <iostream>
#include <memory>
#include <string>

#include "Controller.hpp"
#include "LQR.hpp"
#include "LQRController.hpp"
#include "Linearizer.hpp"
#include "PDController.hpp"
#include "TwoLinkArm.hpp"

Eigen::Vector4d rk4Step(const TwoLinkArm& arm, const Eigen::Vector4d& state,const Eigen::Vector2d& tau, double dt) {
    Eigen::Vector4d k1 = arm.dynamics(state, tau);
    Eigen::Vector4d k2 = arm.dynamics(state + 0.5 * dt * k1, tau);
    Eigen::Vector4d k3 = arm.dynamics(state + 0.5 * dt * k2, tau);
    Eigen::Vector4d k4 = arm.dynamics(state + dt * k3, tau);

    return state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

int main(int argc, char** argv) {
    std::string controller_type = "pd";

    if (argc > 1) {
        controller_type = argv[1];
    }

    if (controller_type != "pd" && controller_type != "lqr") {
        std::cerr << "Usage: ./two_link_arm [pd|lqr]\n";
        return 1;
    }

    std::cout << "Controller: " << controller_type << "\n";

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

    Eigen::Vector2d q_ref;
    q_ref << 0.5, 0.5;

    Eigen::Vector4d x_ref;
    x_ref << q_ref(0), q_ref(1), 0.0, 0.0;

    std::unique_ptr<Controller> controller;

    if (controller_type == "pd") {
        Eigen::Vector2d kp;
        kp << 40.0, 25.0;

        Eigen::Vector2d kd;
        kd << 8.0, 5.0;

        controller = std::make_unique<PDController>(arm, q_ref, kp, kd);
    } else if (controller_type == "lqr") {
        Eigen::Vector2d u_eq = arm.gravity(q_ref);

        Eigen::Matrix4d A;
        Eigen::Matrix<double, 4, 2> B;

        Linearizer::compute(arm, x_ref, u_eq, A, B);

        Eigen::Matrix4d Ad = Eigen::Matrix4d::Identity() + A * dt;
        Eigen::Matrix<double, 4, 2> Bd = B * dt;

        Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
        Q(0, 0) = 100.0;
        Q(1, 1) = 100.0;
        Q(2, 2) = 10.0;
        Q(3, 3) = 10.0;

        Eigen::Matrix2d R = Eigen::Matrix2d::Zero();
        R(0, 0) = 0.1;
        R(1, 1) = 0.1;

        Eigen::Matrix<double, 2, 4> K = LQR::solveDiscreteARE(Ad, Bd, Q, R);

        std::cout << "LQR gain K:\n" << K << "\n";

        controller = std::make_unique<LQRController>(x_ref, u_eq, K);
    }

    const std::string filename = "../data/" + controller_type + ".csv";
    std::ofstream log(filename);

    if (!log.is_open()) {
        std::cerr << "ERROR: could not open " << filename << "\n";
        return 1;
    }

    log << "t,q1,q2,dq1,dq2,x,y,tau1,tau2\n";

    for (int i = 0; i < steps; ++i) {
        const double t = i * dt;

        Eigen::Vector2d q;
        q << state(0), state(1);

        Eigen::Vector2d tau = controller->compute(state);
        Eigen::Vector2d ee = arm.forwardKinematics(q);

        log << t << ","
            << state(0) << ","
            << state(1) << ","
            << state(2) << ","
            << state(3) << ","
            << ee(0) << ","
            << ee(1) << ","
            << tau(0) << ","
            << tau(1) << "\n";

        state = rk4Step(arm, state, tau, dt);
    }

    log.close();

    std::cout << "Wrote " << filename << "\n";

    return 0;
}