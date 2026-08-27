#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <lifecycle_msgs/msg/transition.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "enterprise_arm_control/safety_state_machine.hpp"
#include "enterprise_arm_control/trajectory_validator.hpp"
#include "enterprise_arm_interfaces/msg/arm_state.hpp"
#include "enterprise_arm_interfaces/msg/safety_status.hpp"
#include "enterprise_arm_interfaces/srv/clear_fault.hpp"
#include "enterprise_arm_interfaces/srv/set_control_mode.hpp"
#include "enterprise_arm_interfaces/srv/validate_trajectory.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class SafetySupervisor : public rclcpp_lifecycle::LifecycleNode
{
public:
  SafetySupervisor() : LifecycleNode("arm_safety_supervisor")
  {
    declare_parameter("collision_check_required", true);
    declare_parameter("max_command_age_seconds", 0.5);
    declare_parameter("max_trajectory_duration_seconds", 120.0);
    declare_parameter("limits_file", "");
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      const auto limits_file = get_parameter("limits_file").as_string();
      if (limits_file.empty()) {
        throw std::runtime_error("limits_file parameter is empty");
      }
      validator_ = std::make_unique<enterprise_arm_control::TrajectoryValidator>(
        enterprise_arm_control::TrajectoryValidator::fromYaml(limits_file));
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(get_logger(), "Canonical limit configuration failed: %s", exception.what());
      return CallbackReturn::FAILURE;
    }
    if (!machine_.startInitialization() || !machine_.markReady()) {
      RCLCPP_ERROR(get_logger(), "Invalid safety initialization transition");
      return CallbackReturn::FAILURE;
    }
    safety_publisher_ = create_publisher<enterprise_arm_interfaces::msg::SafetyStatus>(
      "/arm/safety_status", rclcpp::QoS(1).transient_local());
    state_publisher_ = create_publisher<enterprise_arm_interfaces::msg::ArmState>(
      "/arm/state", rclcpp::QoS(1).transient_local());
    validate_service_ = create_service<enterprise_arm_interfaces::srv::ValidateTrajectory>(
      "/arm/validate_trajectory", std::bind(&SafetySupervisor::validate, this,
        std::placeholders::_1, std::placeholders::_2));
    clear_service_ = create_service<enterprise_arm_interfaces::srv::ClearFault>(
      "/arm/clear_fault", std::bind(&SafetySupervisor::clearFault, this,
        std::placeholders::_1, std::placeholders::_2));
    mode_service_ = create_service<enterprise_arm_interfaces::srv::SetControlMode>(
      "/arm/set_control_mode", std::bind(&SafetySupervisor::setMode, this,
        std::placeholders::_1, std::placeholders::_2));
    stop_service_ = create_service<std_srvs::srv::Trigger>(
      "/arm/request_stop", std::bind(&SafetySupervisor::requestStop, this,
        std::placeholders::_1, std::placeholders::_2));
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    safety_publisher_->on_activate();
    state_publisher_->on_activate();
    timer_ = create_wall_timer(std::chrono::milliseconds(200),
      std::bind(&SafetySupervisor::publishStatus, this));
    RCLCPP_INFO(get_logger(), "Safety supervisor active; software checks are non-certified");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    timer_.reset();
    safety_publisher_->on_deactivate();
    state_publisher_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

private:
  static double seconds(const builtin_interfaces::msg::Duration & duration)
  {
    return static_cast<double>(duration.sec) + static_cast<double>(duration.nanosec) * 1.0e-9;
  }

  void validate(
    const std::shared_ptr<enterprise_arm_interfaces::srv::ValidateTrajectory::Request> request,
    std::shared_ptr<enterprise_arm_interfaces::srv::ValidateTrajectory::Response> response)
  {
    enterprise_arm_control::Trajectory trajectory;
    trajectory.joint_names = request->trajectory.joint_names;
    for (const auto & source : request->trajectory.points) {
      trajectory.points.push_back({source.positions, source.velocities, source.accelerations,
        seconds(source.time_from_start)});
    }
    enterprise_arm_control::ValidationContext context;
    context.collision_checked = request->collision_checked;
    context.collision_check_required = get_parameter("collision_check_required").as_bool();
    context.robot_ready = machine_.motionPermitted();
    context.estop_normal = machine_.estopState() == enterprise_arm_control::EstopState::NORMAL;
    context.max_command_age_seconds = get_parameter("max_command_age_seconds").as_double();
    context.max_duration_seconds = get_parameter("max_trajectory_duration_seconds").as_double();
    const auto result = validator_->validate(trajectory, context);
    response->valid = result.valid;
    response->invalid_point_index = static_cast<std::uint32_t>(result.invalid_point_index);
    response->error_code = result.error_code;
    response->message = result.message;
    if (!result.valid) {
      RCLCPP_WARN(get_logger(), "Rejected trajectory: %s — %s",
        result.error_code.c_str(), result.message.c_str());
    }
  }

  void clearFault(
    const std::shared_ptr<enterprise_arm_interfaces::srv::ClearFault::Request> request,
    std::shared_ptr<enterprise_arm_interfaces::srv::ClearFault::Response> response)
  {
    response->success = machine_.reset(request->operator_reason);
    if (response->success) {
      response->success = machine_.markReady();
    }
    response->message = response->success ? "Reset completed" :
      "Reset denied: stop/fault state and operator reason are required";
    fillSafety(response->status);
  }

  void setMode(
    const std::shared_ptr<enterprise_arm_interfaces::srv::SetControlMode::Request> request,
    std::shared_ptr<enterprise_arm_interfaces::srv::SetControlMode::Response> response)
  {
    if (request->mode > enterprise_arm_interfaces::srv::SetControlMode::Request::TRAJECTORY) {
      response->success = false;
      response->message = "Unknown control mode";
      response->active_mode = active_mode_;
      return;
    }
    if (!machine_.motionPermitted()) {
      response->success = false;
      response->message = "Robot is not READY";
      response->active_mode = active_mode_;
      return;
    }
    active_mode_ = request->mode;
    response->success = true;
    response->active_mode = active_mode_;
    response->message = "Mode accepted; switch the matching ros2_control controller before commands";
  }

  void requestStop(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    machine_.requestStop("Software stop requested over ROS service");
    machine_.acknowledgeStop();
    response->success = true;
    response->message = "Stop state latched; certified physical E-stop remains independent";
    RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
  }

  void fillSafety(enterprise_arm_interfaces::msg::SafetyStatus & status)
  {
    status.header.stamp = now();
    status.estop_state = static_cast<std::uint8_t>(machine_.estopState());
    status.motion_permitted = machine_.motionPermitted();
    status.command_fresh = true;
    status.collision_free = true;
    status.joint_limits_ok = true;
    status.controller_ok = true;
    status.fault_code = machine_.faultCode();
    status.detail = machine_.detail();
  }

  void publishStatus()
  {
    enterprise_arm_interfaces::msg::SafetyStatus safety;
    fillSafety(safety);
    safety_publisher_->publish(safety);
    enterprise_arm_interfaces::msg::ArmState state;
    state.header.stamp = now();
    state.state = static_cast<std::uint8_t>(machine_.robotState());
    state.state_label = enterprise_arm_control::SafetyStateMachine::label(machine_.robotState());
    state.motion_enabled = machine_.motionPermitted();
    state.active_controller = "arm_controller";
    state.fault_code = machine_.faultCode();
    state.fault_message = machine_.detail();
    state_publisher_->publish(state);
  }

  enterprise_arm_control::SafetyStateMachine machine_;
  std::unique_ptr<enterprise_arm_control::TrajectoryValidator> validator_;
  std::uint8_t active_mode_{enterprise_arm_interfaces::srv::SetControlMode::Request::TRAJECTORY};
  rclcpp_lifecycle::LifecyclePublisher<enterprise_arm_interfaces::msg::SafetyStatus>::SharedPtr safety_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<enterprise_arm_interfaces::msg::ArmState>::SharedPtr state_publisher_;
  rclcpp::Service<enterprise_arm_interfaces::srv::ValidateTrajectory>::SharedPtr validate_service_;
  rclcpp::Service<enterprise_arm_interfaces::srv::ClearFault>::SharedPtr clear_service_;
  rclcpp::Service<enterprise_arm_interfaces::srv::SetControlMode>::SharedPtr mode_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SafetySupervisor>();
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
