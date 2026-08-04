#include <gtest/gtest.h>

#include <Eigen/Dense>

#include "TwoLinkArm.hpp"

namespace
{
constexpr double kTolerance = 1e-12;
constexpr double kTorquePerturbation = 0.5;
}

class TwoLinkArmTest : public ::testing::Test
{
protected:
    // Use the same parameters as in main.cpp
    TwoLinkArm arm{
        1.0,   // l1
        1.0,   // l2
        1.0,   // m1
        1.0,   // m2
        9.81   // gravity
    };

    Eigen::Vector4d initialState() const
    {
        return Eigen::Vector4d(
            1.0,
           -0.5,
            0.0,
            0.0);
    }
};

TEST_F(TwoLinkArmTest, GravityCompensationProducesEquilibrium)
{
    const Eigen::Vector4d state = initialState();

    const Eigen::Vector2d gravityTorque = arm.gravity(state.head<2>());
    const Eigen::Vector4d derivative = arm.dynamics(state, gravityTorque);

    EXPECT_TRUE(
        derivative.isApprox(Eigen::Vector4d::Zero(), kTolerance));
}

TEST_F(TwoLinkArmTest, JointOnePositiveAndNegativePerturbationAreSymmetric)
{
    const Eigen::Vector4d state = initialState();

    const Eigen::Vector2d gravityTorque = arm.gravity(state.head<2>());

    Eigen::Vector2d positiveTorque = gravityTorque;
    Eigen::Vector2d negativeTorque = gravityTorque;

    positiveTorque(0) += kTorquePerturbation;
    negativeTorque(0) -= kTorquePerturbation;

    const Eigen::Vector4d positiveDerivative = arm.dynamics(state, positiveTorque);
    const Eigen::Vector4d negativeDerivative = arm.dynamics(state, negativeTorque);

    EXPECT_TRUE(
        (positiveDerivative.tail<2>() +
         negativeDerivative.tail<2>())
            .isApprox(Eigen::Vector2d::Zero(), kTolerance));

    EXPECT_GT(positiveDerivative(2), 0.0);
    EXPECT_LT(negativeDerivative(2), 0.0);
}

TEST_F(TwoLinkArmTest, JointTwoPositiveAndNegativePerturbationAreSymmetric)
{
    const Eigen::Vector4d state = initialState();

    const Eigen::Vector2d gravityTorque = arm.gravity(state.head<2>());

    Eigen::Vector2d positiveTorque = gravityTorque;
    Eigen::Vector2d negativeTorque = gravityTorque;

    positiveTorque(1) += kTorquePerturbation;
    negativeTorque(1) -= kTorquePerturbation;

    const Eigen::Vector4d positiveDerivative = arm.dynamics(state, positiveTorque);

    const Eigen::Vector4d negativeDerivative = arm.dynamics(state, negativeTorque);

    EXPECT_TRUE(
        (positiveDerivative.tail<2>() + negativeDerivative.tail<2>()).isApprox(Eigen::Vector2d::Zero(), kTolerance));

    EXPECT_GT(positiveDerivative(3), 0.0);
    EXPECT_LT(negativeDerivative(3), 0.0);
}