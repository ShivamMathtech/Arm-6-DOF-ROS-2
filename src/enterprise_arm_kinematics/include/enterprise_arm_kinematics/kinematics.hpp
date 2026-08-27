#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace enterprise_arm_kinematics
{

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

struct JointLimits
{
  Vector6d lower;
  Vector6d upper;
};

struct SolverOptions
{
  double position_tolerance{1.0e-4};
  double orientation_tolerance{1.0e-3};
  double damping{1.0e-2};
  double max_step_norm{0.20};
  std::size_t max_iterations{200};
  double timeout_seconds{0.10};
};

enum class SingularityLevel : std::uint8_t
{
  NORMAL = 0,
  WARNING = 1,
  NEAR_SINGULARITY = 2,
  SINGULAR = 3
};

struct SingularityMetrics
{
  double manipulability{0.0};
  double condition_number{std::numeric_limits<double>::infinity()};
  double smallest_singular_value{0.0};
  SingularityLevel level{SingularityLevel::SINGULAR};
};

struct IkResult
{
  bool success{false};
  Vector6d solution{Vector6d::Zero()};
  std::size_t iterations{0};
  double position_error{std::numeric_limits<double>::infinity()};
  double orientation_error{std::numeric_limits<double>::infinity()};
  SingularityMetrics singularity;
  std::string diagnostic;
};

class Kinematics
{
public:
  explicit Kinematics(JointLimits limits = defaultLimits());

  [[nodiscard]] Eigen::Isometry3d forward(const Vector6d & q) const;
  [[nodiscard]] Matrix6d jacobian(const Vector6d & q) const;
  [[nodiscard]] Vector6d cartesianVelocity(const Vector6d & q, const Vector6d & q_dot) const;
  [[nodiscard]] SingularityMetrics singularityMetrics(const Vector6d & q) const;
  [[nodiscard]] IkResult solveIk(
    const Eigen::Isometry3d & target, const Vector6d & seed,
    const SolverOptions & options = SolverOptions{}) const;
  [[nodiscard]] bool withinLimits(const Vector6d & q, double margin = 0.0) const;
  [[nodiscard]] const JointLimits & limits() const noexcept {return limits_;}

  static JointLimits defaultLimits();

private:
  [[nodiscard]] IkResult solveFromGuess(
    const Eigen::Isometry3d & target, const Vector6d & guess,
    const SolverOptions & options,
    const std::chrono::steady_clock::time_point & deadline) const;
  [[nodiscard]] static Vector6d poseError(
    const Eigen::Isometry3d & current, const Eigen::Isometry3d & target);
  [[nodiscard]] Vector6d clamp(const Vector6d & q) const;

  JointLimits limits_;
  std::array<Eigen::Vector3d, 6> joint_offsets_;
  std::array<Eigen::Vector3d, 6> joint_axes_;
  Eigen::Vector3d tool_offset_;
};

}  // namespace enterprise_arm_kinematics
