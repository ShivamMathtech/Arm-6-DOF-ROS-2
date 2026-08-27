#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace enterprise_arm_control
{

constexpr std::size_t kJointCount = 6;

struct JointLimit
{
  double minimum;
  double maximum;
  double max_velocity;
  double max_acceleration;
};

struct TrajectoryPoint
{
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> accelerations;
  double time_from_start{0.0};
};

struct Trajectory
{
  std::vector<std::string> joint_names;
  std::vector<TrajectoryPoint> points;
};

struct ValidationContext
{
  bool collision_checked{false};
  bool collision_check_required{true};
  bool controller_available{true};
  bool robot_ready{true};
  bool estop_normal{true};
  double command_age_seconds{0.0};
  double max_command_age_seconds{0.5};
  double max_duration_seconds{120.0};
};

struct ValidationResult
{
  bool valid{false};
  std::size_t invalid_point_index{0};
  std::string error_code;
  std::string message;
};

class TrajectoryValidator
{
public:
  explicit TrajectoryValidator(
    std::array<JointLimit, kJointCount> limits = defaultLimits());
  [[nodiscard]] static TrajectoryValidator fromYaml(const std::string & path);
  [[nodiscard]] ValidationResult validate(
    const Trajectory & trajectory, const ValidationContext & context) const;
  [[nodiscard]] static std::array<std::string, kJointCount> jointNames();
  [[nodiscard]] static std::array<JointLimit, kJointCount> defaultLimits();

private:
  std::array<JointLimit, kJointCount> limits_;
};

}  // namespace enterprise_arm_control
