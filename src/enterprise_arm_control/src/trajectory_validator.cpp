#include "enterprise_arm_control/trajectory_validator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <yaml-cpp/yaml.h>

namespace enterprise_arm_control
{
namespace
{
ValidationResult failure(std::string code, std::string message, std::size_t index = 0)
{
  return {false, index, std::move(code), std::move(message)};
}

bool validVectorSize(const std::vector<double> & values)
{
  return values.empty() || values.size() == kJointCount;
}
}  // namespace

TrajectoryValidator::TrajectoryValidator(std::array<JointLimit, kJointCount> limits)
: limits_(std::move(limits))
{
}

TrajectoryValidator TrajectoryValidator::fromYaml(const std::string & path)
{
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node joint_limits = root["joint_limits"];
  if (!joint_limits || !joint_limits.IsMap()) {
    throw std::runtime_error("joint_limits map is missing from " + path);
  }
  std::array<JointLimit, kJointCount> parsed{};
  const auto names = jointNames();
  for (std::size_t index = 0; index < names.size(); ++index) {
    const auto node = joint_limits[names[index]];
    if (!node) {
      throw std::runtime_error("Missing " + names[index] + " in " + path);
    }
    parsed[index] = {node["min_position"].as<double>(), node["max_position"].as<double>(),
      node["max_velocity"].as<double>(), node["max_acceleration"].as<double>()};
    if (!(parsed[index].minimum < parsed[index].maximum) ||
      parsed[index].max_velocity <= 0.0 || parsed[index].max_acceleration <= 0.0)
    {
      throw std::runtime_error("Invalid limits for " + names[index] + " in " + path);
    }
  }
  return TrajectoryValidator(parsed);
}

std::array<std::string, kJointCount> TrajectoryValidator::jointNames()
{
  return {{"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"}};
}

std::array<JointLimit, kJointCount> TrajectoryValidator::defaultLimits()
{
  constexpr double pi = 3.14159265358979323846;
  return {{{-pi, pi, 2.0, 4.0},
    {-2.35, 2.35, 1.8, 3.5},
    {-2.60, 2.60, 2.0, 4.0},
    {-pi, pi, 3.0, 6.0},
    {-2.10, 2.10, 3.0, 6.0},
    {-2.0 * pi, 2.0 * pi, 4.0, 8.0}}};
}

ValidationResult TrajectoryValidator::validate(
  const Trajectory & trajectory, const ValidationContext & context) const
{
  if (!context.estop_normal) {
    return failure("ESTOP_ACTIVE", "Motion is prohibited until the stop is safely reset");
  }
  if (!context.robot_ready) {
    return failure("ROBOT_NOT_READY", "Robot state does not permit motion");
  }
  if (!context.controller_available) {
    return failure("CONTROLLER_UNAVAILABLE", "Trajectory controller is unavailable");
  }
  if (!std::isfinite(context.command_age_seconds) ||
    context.command_age_seconds < 0.0 ||
    context.command_age_seconds > context.max_command_age_seconds)
  {
    return failure("STALE_COMMAND", "Trajectory command timestamp is stale or invalid");
  }
  if (context.collision_check_required && !context.collision_checked) {
    return failure("COLLISION_CHECK_REQUIRED", "MoveIt collision acceptance was not supplied");
  }
  if (trajectory.joint_names.size() != kJointCount) {
    return failure("INVALID_JOINT_COUNT", "Trajectory must name exactly six joints");
  }
  const auto expected_names = jointNames();
  if (!std::equal(trajectory.joint_names.begin(), trajectory.joint_names.end(),
    expected_names.begin()))
  {
    return failure("INVALID_JOINT_ORDER", "Joint names must be joint_1 through joint_6 in order");
  }
  if (trajectory.points.empty()) {
    return failure("EMPTY_TRAJECTORY", "Trajectory contains no points");
  }

  double previous_time = -std::numeric_limits<double>::infinity();
  for (std::size_t point_index = 0; point_index < trajectory.points.size(); ++point_index) {
    const auto & point = trajectory.points[point_index];
    if (point.positions.size() != kJointCount ||
      !validVectorSize(point.velocities) || !validVectorSize(point.accelerations))
    {
      return failure("INVALID_POINT_SIZE", "Each populated point field must contain six values",
        point_index);
    }
    if (!std::isfinite(point.time_from_start) || point.time_from_start <= previous_time ||
      point.time_from_start < 0.0)
    {
      return failure("INVALID_TIMESTAMP", "Point times must be finite, non-negative and increasing",
        point_index);
    }
    if (point.time_from_start > context.max_duration_seconds) {
      return failure("DURATION_EXCEEDED", "Trajectory duration exceeds configured maximum",
        point_index);
    }

    for (std::size_t joint = 0; joint < kJointCount; ++joint) {
      const double position = point.positions[joint];
      if (!std::isfinite(position)) {
        return failure("NONFINITE_COMMAND", "Position contains NaN or infinity", point_index);
      }
      if (position < limits_[joint].minimum || position > limits_[joint].maximum) {
        return failure("JOINT_LIMIT_VIOLATION", "Position exceeds canonical joint limits", point_index);
      }
      if (!point.velocities.empty() &&
        (!std::isfinite(point.velocities[joint]) ||
        std::abs(point.velocities[joint]) > limits_[joint].max_velocity))
      {
        return failure("VELOCITY_LIMIT_VIOLATION", "Velocity is non-finite or excessive", point_index);
      }
      if (!point.accelerations.empty() &&
        (!std::isfinite(point.accelerations[joint]) ||
        std::abs(point.accelerations[joint]) > limits_[joint].max_acceleration))
      {
        return failure("ACCELERATION_LIMIT_VIOLATION", "Acceleration is non-finite or excessive",
          point_index);
      }
      if (point_index > 0) {
        const auto & previous = trajectory.points[point_index - 1];
        const double delta_time = point.time_from_start - previous.time_from_start;
        const double derived_velocity = std::abs(position - previous.positions[joint]) / delta_time;
        if (derived_velocity > limits_[joint].max_velocity * 1.01) {
          return failure("DERIVED_VELOCITY_LIMIT_VIOLATION",
            "Segment position delta implies excessive velocity", point_index);
        }
      }
    }
    previous_time = point.time_from_start;
  }
  return {true, 0, "OK", "Trajectory passed software validation"};
}

}  // namespace enterprise_arm_control
