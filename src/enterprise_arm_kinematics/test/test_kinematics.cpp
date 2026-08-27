#include <cmath>

#include <gtest/gtest.h>

#include "enterprise_arm_kinematics/kinematics.hpp"

using enterprise_arm_kinematics::Kinematics;
using enterprise_arm_kinematics::SolverOptions;
using enterprise_arm_kinematics::Vector6d;

TEST(Kinematics, ZeroConfigurationMatchesModelGeometry)
{
  const Kinematics kinematics;
  const auto transform = kinematics.forward(Vector6d::Zero());
  EXPECT_NEAR(transform.translation().x(), 1.10, 1.0e-12);
  EXPECT_NEAR(transform.translation().y(), 0.0, 1.0e-12);
  EXPECT_NEAR(transform.translation().z(), 0.42, 1.0e-12);
  EXPECT_TRUE(transform.linear().isApprox(Eigen::Matrix3d::Identity(), 1.0e-12));
}

TEST(Kinematics, JacobianTranslationalPartMatchesFiniteDifference)
{
  const Kinematics kinematics;
  Vector6d q;
  q << 0.2, -0.5, 0.8, 0.3, -0.4, 0.1;
  const auto jacobian = kinematics.jacobian(q);
  constexpr double epsilon = 1.0e-7;
  for (Eigen::Index joint = 0; joint < 6; ++joint) {
    auto perturbed = q;
    perturbed(joint) += epsilon;
    const auto numerical = (kinematics.forward(perturbed).translation() -
      kinematics.forward(q).translation()) / epsilon;
    EXPECT_TRUE(numerical.isApprox(jacobian.block<3, 1>(0, joint), 1.0e-5));
  }
}

TEST(Kinematics, IkRoundTripIsVerifiedByFk)
{
  const Kinematics kinematics;
  Vector6d expected;
  expected << 0.35, -0.75, 1.05, 0.25, 0.55, -0.3;
  Vector6d seed;
  seed << 0.25, -0.65, 0.95, 0.2, 0.5, -0.2;
  SolverOptions options;
  options.timeout_seconds = 1.0;
  const auto target = kinematics.forward(expected);
  const auto result = kinematics.solveIk(target, seed, options);
  ASSERT_TRUE(result.success) << result.diagnostic;
  EXPECT_LT((kinematics.forward(result.solution).translation() - target.translation()).norm(),
    options.position_tolerance);
  EXPECT_TRUE(kinematics.withinLimits(result.solution));
}

TEST(Kinematics, RejectsInvalidSeed)
{
  const Kinematics kinematics;
  Vector6d seed = Vector6d::Zero();
  seed(2) = std::numeric_limits<double>::quiet_NaN();
  const auto result = kinematics.solveIk(Eigen::Isometry3d::Identity(), seed);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.diagnostic, "INVALID_INPUT");
}
