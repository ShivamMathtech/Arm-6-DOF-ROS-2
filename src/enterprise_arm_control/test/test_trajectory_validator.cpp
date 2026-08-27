#include <limits>

#include <gtest/gtest.h>

#include "enterprise_arm_control/trajectory_validator.hpp"

using enterprise_arm_control::Trajectory;
using enterprise_arm_control::TrajectoryPoint;
using enterprise_arm_control::TrajectoryValidator;
using enterprise_arm_control::ValidationContext;

namespace
{
Trajectory validTrajectory()
{
  return {std::vector<std::string>{"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"},
    std::vector<TrajectoryPoint>{
      {{0.0, -0.6, 1.1, 0.0, 0.7, 0.0}, {}, {}, 0.0},
      {{0.2, -0.5, 1.0, 0.1, 0.6, -0.1}, {}, {}, 2.0}}};
}
}

TEST(TrajectoryValidator, AcceptsValidCollisionCheckedTrajectory)
{
  const TrajectoryValidator validator;
  ValidationContext context;
  context.collision_checked = true;
  EXPECT_TRUE(validator.validate(validTrajectory(), context).valid);
}

TEST(TrajectoryValidator, LoadsCanonicalLimitsFile)
{
  const auto validator = TrajectoryValidator::fromYaml(LIMITS_FILE);
  ValidationContext context;
  context.collision_checked = true;
  EXPECT_TRUE(validator.validate(validTrajectory(), context).valid);
}

TEST(TrajectoryValidator, RejectsNonfinitePosition)
{
  const TrajectoryValidator validator;
  auto trajectory = validTrajectory();
  trajectory.points[1].positions[3] = std::numeric_limits<double>::quiet_NaN();
  ValidationContext context;
  context.collision_checked = true;
  const auto result = validator.validate(trajectory, context);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.error_code, "NONFINITE_COMMAND");
}

TEST(TrajectoryValidator, RejectsMissingCollisionAcceptance)
{
  const TrajectoryValidator validator;
  const auto result = validator.validate(validTrajectory(), ValidationContext{});
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.error_code, "COLLISION_CHECK_REQUIRED");
}

TEST(TrajectoryValidator, RejectsDerivedVelocityViolation)
{
  const TrajectoryValidator validator;
  auto trajectory = validTrajectory();
  trajectory.points[1].time_from_start = 0.01;
  ValidationContext context;
  context.collision_checked = true;
  const auto result = validator.validate(trajectory, context);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.error_code, "DERIVED_VELOCITY_LIMIT_VIOLATION");
}
