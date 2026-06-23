#pragma once

#include <Eigen/Dense>

class TwoLinkArm {
public:
    TwoLinkArm(double l1, double l2, double m1, double m2, double g);

    Eigen::Vector2d forwardKinematics(const Eigen::Vector2d& q) const;
    Eigen::Vector4d dynamics(const Eigen::Vector4d& state, const Eigen::Vector2d& tau) const;
    Eigen::Vector2d gravity(const Eigen::Vector2d &q) const;
    double l1() const;
    double l2() const;

  private:
    double l1_;
    double l2_;
    double m1_;
    double m2_;
    double g_;
};