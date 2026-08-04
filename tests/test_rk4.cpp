#include <gtest/gtest.h>

#include <Eigen/Dense>

#include "RK4.hpp"
#include "TwoLinkArm.hpp"

namespace {
constexpr double kTimeStep = 0.001;
constexpr double kTorquePerturbation = 0.5;
constexpr double kEquilibriumTolerance = 1e-12;
constexpr double kSymmetryTolerance = 1e-8;
} // namespace

class RK4Test : public ::testing::Test {
protected:
  TwoLinkArm arm{
      1.0, // l1
      1.0, // l2
      1.0, // m1
      1.0, // m2
      9.81 // gravity
  };

  static Eigen::Vector4d initialState() {
    return Eigen::Vector4d(1.0, -0.5, 0.0, 0.0);
  }
};

TEST_F(RK4Test, GravityCompensationPreservesEquilibrium) {

  const Eigen::Vector4d state = initialState();
  const Eigen::Vector2d gravityTorque = arm.gravity(state.head<2>());
  const Eigen::Vector4d nextState = rk4Step(arm, state, gravityTorque, kTimeStep);

  EXPECT_TRUE(nextState.isApprox(state, kEquilibriumTolerance))
      << "Initial state: " << state.transpose()
      << "\nNext state: " << nextState.transpose()
      << "\nDifference: " << (nextState - state).transpose();
}

TEST_F(RK4Test, PositiveJointOneTorqueIncreasesJointOneVelocity) {
  const Eigen::Vector4d state = initialState();
  Eigen::Vector2d torque = arm.gravity(state.head<2>());
  torque(0) += kTorquePerturbation;
  const Eigen::Vector4d nextState = rk4Step(arm, state, torque, kTimeStep);

  EXPECT_GT(nextState(2), state(2));
  EXPECT_GT(nextState(0), state(0));
}

TEST_F(RK4Test, NegativeJointOneTorqueDecreasesJointOneVelocity) {
  const Eigen::Vector4d state = initialState();
  Eigen::Vector2d torque = arm.gravity(state.head<2>());
  torque(0) -= kTorquePerturbation;
  const Eigen::Vector4d nextState = rk4Step(arm, state, torque, kTimeStep);

  EXPECT_LT(nextState(2), state(2));
  EXPECT_LT(nextState(0), state(0));

}

TEST_F(RK4Test, PositiveJointTwoTorqueIncreasesJointTwoVelocity) {
  const Eigen::Vector4d state = initialState();
  Eigen::Vector2d torque = arm.gravity(state.head<2>());
  torque(1) += kTorquePerturbation;
  const Eigen::Vector4d nextState = rk4Step(arm, state, torque, kTimeStep);

  EXPECT_GT(nextState(3), state(3));
  EXPECT_GT(nextState(1), state(1));

}

TEST_F(RK4Test, NegativeJointTwoTorqueDecreasesJointTwoVelocity) {
  const Eigen::Vector4d state = initialState();
  Eigen::Vector2d torque = arm.gravity(state.head<2>());
  torque(1) -= kTorquePerturbation;
  const Eigen::Vector4d nextState = rk4Step(arm, state, torque, kTimeStep);

  EXPECT_LT(nextState(3), state(3));
  EXPECT_LT(nextState(1), state(1));

}

TEST_F(RK4Test, OppositeJointOnePerturbationsAreApproximatelySymmetric) {
  const Eigen::Vector4d state = initialState();
  const Eigen::Vector2d gravityTorque = arm.gravity(state.head<2>());

  Eigen::Vector2d positiveTorque = gravityTorque;
  Eigen::Vector2d negativeTorque = gravityTorque;

  positiveTorque(0) += kTorquePerturbation;
  negativeTorque(0) -= kTorquePerturbation;

  const Eigen::Vector4d positiveState =
      rk4Step(arm, state, positiveTorque, kTimeStep);
  const Eigen::Vector4d negativeState =
      rk4Step(arm, state, negativeTorque, kTimeStep);
  const Eigen::Vector4d symmetricDifference =
      (positiveState - state) + (negativeState - state);

  EXPECT_LT(symmetricDifference.cwiseAbs().maxCoeff(), kSymmetryTolerance)
      << "Positive change: " << (positiveState - state).transpose()
      << "\nNegative change: " << (negativeState - state).transpose()
      << "\nSymmetry difference: " << symmetricDifference.transpose();
}

TEST_F(RK4Test, SmallerTimeStepProducesConsistentResult) {
  const Eigen::Vector4d state = initialState();

  Eigen::Vector2d torque = arm.gravity(state.head<2>());

  torque(0) += kTorquePerturbation;

  const Eigen::Vector4d oneFullStep = rk4Step(arm, state, torque, kTimeStep);

  const Eigen::Vector4d firstHalfStep =
      rk4Step(arm, state, torque, 0.5 * kTimeStep);
  const Eigen::Vector4d twoHalfSteps =
      rk4Step(arm, firstHalfStep, torque, 0.5 * kTimeStep);

  EXPECT_TRUE(oneFullStep.isApprox(twoHalfSteps, 1e-10))
      << "One full step: " << oneFullStep.transpose()
      << "\nTwo half steps: " << twoHalfSteps.transpose()
      << "\nDifference: " << (oneFullStep - twoHalfSteps).transpose();
}
TEST_F(RK4Test, OneStepMatchesReferenceIntegration) {
  const Eigen::Vector4d state = initialState();

  Eigen::Vector2d torque = arm.gravity(state.head<2>());

  torque(0) += kTorquePerturbation;

  constexpr double dt = 0.001;

  const Eigen::Vector4d oneStep = rk4Step(arm, state, torque, dt);

  Eigen::Vector4d reference = state;

  constexpr int subSteps = 100;

  for (int i = 0; i < subSteps; ++i) {
    reference = rk4Step(arm, reference, torque, dt / subSteps);
  }

  EXPECT_TRUE(oneStep.isApprox(reference, 1e-10))
      << "\nOne step : " << oneStep.transpose()
      << "\nReference: " << reference.transpose()
      << "\nDifference: " << (oneStep - reference).transpose();
}