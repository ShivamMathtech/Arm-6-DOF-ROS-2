#include <algorithm>
#include <array>
#include <functional>
#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>

#include "enterprise_arm_interfaces/msg/kinematics_status.hpp"
#include "enterprise_arm_interfaces/srv/compute_fk.hpp"
#include "enterprise_arm_interfaces/srv/compute_ik.hpp"
#include "enterprise_arm_kinematics/kinematics.hpp"

namespace
{
geometry_msgs::msg::Pose toPose(const Eigen::Isometry3d & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond quaternion(transform.linear());
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  pose.orientation.w = quaternion.w();
  return pose;
}

Eigen::Isometry3d fromPose(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaterniond quaternion(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = {pose.position.x, pose.position.y, pose.position.z};
  transform.linear() = quaternion.normalized().toRotationMatrix();
  return transform;
}
}  // namespace

class KinematicsNode : public rclcpp::Node
{
public:
  KinematicsNode() : Node("arm_kinematics")
  {
    options_.position_tolerance = declare_parameter("position_tolerance", 1.0e-4);
    options_.orientation_tolerance = declare_parameter("orientation_tolerance", 1.0e-3);
    options_.damping = declare_parameter("damping", 1.0e-2);
    options_.max_iterations = static_cast<std::size_t>(declare_parameter("max_iterations", 200));
    options_.timeout_seconds = declare_parameter("timeout_seconds", 0.15);
    fk_service_ = create_service<enterprise_arm_interfaces::srv::ComputeFK>(
      "/arm/compute_fk", std::bind(&KinematicsNode::computeFk, this,
        std::placeholders::_1, std::placeholders::_2));
    ik_service_ = create_service<enterprise_arm_interfaces::srv::ComputeIK>(
      "/arm/compute_ik", std::bind(&KinematicsNode::computeIk, this,
        std::placeholders::_1, std::placeholders::_2));
    RCLCPP_INFO(get_logger(), "Kinematics services ready for enterprise_arm_6dof");
  }

private:
  static enterprise_arm_kinematics::Vector6d toVector(const std::array<double, 6> & values)
  {
    enterprise_arm_kinematics::Vector6d vector;
    for (std::size_t index = 0; index < values.size(); ++index) {
      vector(static_cast<Eigen::Index>(index)) = values[index];
    }
    return vector;
  }

  static void fillStatus(
    const enterprise_arm_kinematics::IkResult & source,
    enterprise_arm_interfaces::msg::KinematicsStatus & target)
  {
    target.converged = source.success;
    target.iterations = static_cast<std::uint32_t>(source.iterations);
    target.position_error = source.position_error;
    target.orientation_error = source.orientation_error;
    target.manipulability = source.singularity.manipulability;
    target.condition_number = source.singularity.condition_number;
    target.smallest_singular_value = source.singularity.smallest_singular_value;
    target.singularity_level = static_cast<std::uint8_t>(source.singularity.level);
    target.detail = source.diagnostic;
  }

  void computeFk(
    const std::shared_ptr<enterprise_arm_interfaces::srv::ComputeFK::Request> request,
    std::shared_ptr<enterprise_arm_interfaces::srv::ComputeFK::Response> response)
  {
    const auto joints = toVector(request->joint_positions);
    if (!kinematics_.withinLimits(joints)) {
      response->success = false;
      response->message = "JOINT_LIMIT_VIOLATION";
      return;
    }
    const auto transform = kinematics_.forward(joints);
    response->success = true;
    response->pose.header.stamp = now();
    response->pose.header.frame_id = "base_link";
    response->pose.pose = toPose(transform);
    for (Eigen::Index row = 0; row < 4; ++row) {
      for (Eigen::Index column = 0; column < 4; ++column) {
        response->transform_row_major[static_cast<std::size_t>(4 * row + column)] =
          transform.matrix()(row, column);
      }
    }
    const auto metrics = kinematics_.singularityMetrics(joints);
    response->status.converged = true;
    response->status.singularity_level = static_cast<std::uint8_t>(metrics.level);
    response->status.manipulability = metrics.manipulability;
    response->status.condition_number = metrics.condition_number;
    response->status.smallest_singular_value = metrics.smallest_singular_value;
    response->status.detail = "FK_OK";
    response->message = "FK_OK";
  }

  void computeIk(
    const std::shared_ptr<enterprise_arm_interfaces::srv::ComputeIK::Request> request,
    std::shared_ptr<enterprise_arm_interfaces::srv::ComputeIK::Response> response)
  {
    auto request_options = options_;
    if (request->timeout > 0.0) {
      request_options.timeout_seconds = std::min(request->timeout, 5.0);
    }
    const auto result = kinematics_.solveIk(
      fromPose(request->target.pose), toVector(request->seed), request_options);
    response->success = result.success;
    for (Eigen::Index index = 0; index < result.solution.size(); ++index) {
      response->solution[static_cast<std::size_t>(index)] = result.solution(index);
    }
    fillStatus(result, response->status);
    response->status.header.stamp = now();
    response->status.header.frame_id = "base_link";
    response->message = result.diagnostic;
  }

  enterprise_arm_kinematics::Kinematics kinematics_;
  enterprise_arm_kinematics::SolverOptions options_;
  rclcpp::Service<enterprise_arm_interfaces::srv::ComputeFK>::SharedPtr fk_service_;
  rclcpp::Service<enterprise_arm_interfaces::srv::ComputeIK>::SharedPtr ik_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KinematicsNode>());
  rclcpp::shutdown();
  return 0;
}
