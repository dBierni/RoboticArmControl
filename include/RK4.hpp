#pragma once

#include <Eigen/Dense>

class TwoLinkArm;

Eigen::Vector4d rk4Step(const TwoLinkArm &arm, const Eigen::Vector4d &state, const Eigen::Vector2d &torque, double dt); //
