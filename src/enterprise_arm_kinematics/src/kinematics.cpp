#include "enterprise_arm_kinematics/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/SVD>

namespace enterprise_arm_kinematics
{

Kinematics::Kinematics(JointLimits limits)
: limits_(std::move(limits)),
  joint_offsets_{{
      {0.0, 0.0, 0.18},
      {0.0, 0.0, 0.24},
      {0.42, 0.0, 0.0},
      {0.36, 0.0, 0.0},
      {0.12, 0.0, 0.0},
      {0.10, 0.0, 0.0}}},
  joint_axes_{{
      {0.0, 0.0, 1.0},
      {0.0, 1.0, 0.0},
      {0.0, 1.0, 0.0},
      {1.0, 0.0, 0.0},
      {0.0, 1.0, 0.0},
      {1.0, 0.0, 0.0}}},
  tool_offset_{0.10, 0.0, 0.0}
{
}

JointLimits Kinematics::defaultLimits()
{
  constexpr double pi = 3.14159265358979323846;
  JointLimits limits;
  limits.lower << -pi, -2.35, -2.60, -pi, -2.10, -2.0 * pi;
  limits.upper << pi, 2.35, 2.60, pi, 2.10, 2.0 * pi;
  return limits;
}

Eigen::Isometry3d Kinematics::forward(const Vector6d & q) const
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  for (Eigen::Index index = 0; index < q.size(); ++index) {
    transform.translate(joint_offsets_.at(static_cast<std::size_t>(index)));
    transform.rotate(Eigen::AngleAxisd(
      q(index), joint_axes_.at(static_cast<std::size_t>(index))));
  }
  transform.translate(tool_offset_);
  return transform;
}

Matrix6d Kinematics::jacobian(const Vector6d & q) const
{
  std::array<Eigen::Vector3d, 6> origins;
  std::array<Eigen::Vector3d, 6> axes;
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  for (Eigen::Index index = 0; index < q.size(); ++index) {
    transform.translate(joint_offsets_.at(static_cast<std::size_t>(index)));
    origins.at(static_cast<std::size_t>(index)) = transform.translation();
    axes.at(static_cast<std::size_t>(index)) =
      transform.linear() * joint_axes_.at(static_cast<std::size_t>(index));
    transform.rotate(Eigen::AngleAxisd(
      q(index), joint_axes_.at(static_cast<std::size_t>(index))));
  }
  transform.translate(tool_offset_);

  Matrix6d result;
  for (Eigen::Index index = 0; index < q.size(); ++index) {
    const auto axis = axes.at(static_cast<std::size_t>(index));
    result.block<3, 1>(0, index) = axis.cross(transform.translation() -
      origins.at(static_cast<std::size_t>(index)));
    result.block<3, 1>(3, index) = axis;
  }
  return result;
}

Vector6d Kinematics::cartesianVelocity(const Vector6d & q, const Vector6d & q_dot) const
{
  return jacobian(q) * q_dot;
}

SingularityMetrics Kinematics::singularityMetrics(const Vector6d & q) const
{
  const Eigen::JacobiSVD<Matrix6d> svd(jacobian(q), Eigen::ComputeFullU | Eigen::ComputeFullV);
  const auto singular_values = svd.singularValues();
  SingularityMetrics metrics;
  metrics.smallest_singular_value = singular_values.minCoeff();
  const double largest = singular_values.maxCoeff();
  metrics.manipulability = singular_values.prod();
  metrics.condition_number = metrics.smallest_singular_value > 1.0e-12 ?
    largest / metrics.smallest_singular_value : std::numeric_limits<double>::infinity();
  if (metrics.smallest_singular_value < 1.0e-5) {
    metrics.level = SingularityLevel::SINGULAR;
  } else if (metrics.smallest_singular_value < 1.0e-3) {
    metrics.level = SingularityLevel::NEAR_SINGULARITY;
  } else if (metrics.smallest_singular_value < 1.0e-2 || metrics.condition_number > 150.0) {
    metrics.level = SingularityLevel::WARNING;
  } else {
    metrics.level = SingularityLevel::NORMAL;
  }
  return metrics;
}

Vector6d Kinematics::poseError(
  const Eigen::Isometry3d & current, const Eigen::Isometry3d & target)
{
  Vector6d error;
  error.head<3>() = target.translation() - current.translation();
  const Eigen::Matrix3d rotation_error = target.linear() * current.linear().transpose();
  const Eigen::AngleAxisd angle_axis(rotation_error);
  if (std::isfinite(angle_axis.angle()) && angle_axis.axis().allFinite()) {
    error.tail<3>() = angle_axis.angle() * angle_axis.axis();
  } else {
    error.tail<3>().setZero();
  }
  return error;
}

Vector6d Kinematics::clamp(const Vector6d & q) const
{
  return q.cwiseMax(limits_.lower).cwiseMin(limits_.upper);
}

bool Kinematics::withinLimits(const Vector6d & q, double margin) const
{
  return q.allFinite() &&
         (q.array() >= (limits_.lower.array() + margin)).all() &&
         (q.array() <= (limits_.upper.array() - margin)).all();
}

IkResult Kinematics::solveFromGuess(
  const Eigen::Isometry3d & target, const Vector6d & guess,
  const SolverOptions & options,
  const std::chrono::steady_clock::time_point & deadline) const
{
  IkResult result;
  result.solution = clamp(guess);
  for (std::size_t iteration = 0; iteration < options.max_iterations; ++iteration) {
    if (std::chrono::steady_clock::now() >= deadline) {
      result.diagnostic = "IK_TIMEOUT";
      break;
    }
    const auto current = forward(result.solution);
    const Vector6d error = poseError(current, target);
    result.position_error = error.head<3>().norm();
    result.orientation_error = error.tail<3>().norm();
    result.iterations = iteration + 1;
    if (result.position_error <= options.position_tolerance &&
      result.orientation_error <= options.orientation_tolerance)
    {
      result.success = withinLimits(result.solution);
      result.singularity = singularityMetrics(result.solution);
      result.diagnostic = result.success ? "IK_CONVERGED" : "JOINT_LIMIT_VIOLATION";
      return result;
    }

    const Matrix6d jacobian_matrix = jacobian(result.solution);
    const Matrix6d regularizer =
      options.damping * options.damping * Matrix6d::Identity();
    Vector6d delta = jacobian_matrix.transpose() *
      (jacobian_matrix * jacobian_matrix.transpose() + regularizer).ldlt().solve(error);
    if (!delta.allFinite()) {
      result.diagnostic = "NUMERICAL_FAILURE";
      break;
    }
    if (delta.norm() > options.max_step_norm) {
      delta *= options.max_step_norm / delta.norm();
    }
    result.solution = clamp(result.solution + delta);
  }
  result.singularity = singularityMetrics(result.solution);
  if (result.diagnostic.empty()) {
    result.diagnostic = "MAX_ITERATIONS";
  }
  return result;
}

IkResult Kinematics::solveIk(
  const Eigen::Isometry3d & target, const Vector6d & seed,
  const SolverOptions & options) const
{
  if (!target.matrix().allFinite() || !seed.allFinite()) {
    IkResult invalid;
    invalid.diagnostic = "INVALID_INPUT";
    return invalid;
  }
  if (options.position_tolerance <= 0.0 || options.orientation_tolerance <= 0.0 ||
    options.damping <= 0.0 || options.max_iterations == 0 || options.timeout_seconds <= 0.0)
  {
    IkResult invalid;
    invalid.diagnostic = "INVALID_OPTIONS";
    return invalid;
  }

  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(options.timeout_seconds));
  const std::array<Vector6d, 3> guesses{{
      clamp(seed),
      (Vector6d() << 0.0, -0.6, 1.1, 0.0, 0.7, 0.0).finished(),
      Vector6d::Zero()}};

  IkResult best;
  for (const auto & guess : guesses) {
    auto candidate = solveFromGuess(target, guess, options, deadline);
    if (candidate.success) {
      const auto verified = poseError(forward(candidate.solution), target);
      candidate.position_error = verified.head<3>().norm();
      candidate.orientation_error = verified.tail<3>().norm();
      candidate.success = candidate.position_error <= options.position_tolerance &&
        candidate.orientation_error <= options.orientation_tolerance && withinLimits(candidate.solution);
      candidate.diagnostic = candidate.success ? "IK_CONVERGED_VERIFIED" : "FK_VERIFICATION_FAILED";
      if (candidate.success) {
        return candidate;
      }
    }
    if (candidate.position_error + candidate.orientation_error <
      best.position_error + best.orientation_error)
    {
      best = candidate;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
  }
  return best;
}

}  // namespace enterprise_arm_kinematics
