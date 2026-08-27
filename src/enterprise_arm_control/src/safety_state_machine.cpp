#include "enterprise_arm_control/safety_state_machine.hpp"

#include <utility>

namespace enterprise_arm_control
{

bool SafetyStateMachine::startInitialization()
{
  if (robot_state_ != RobotState::UNINITIALIZED || estop_state_ != EstopState::NORMAL) {return false;}
  robot_state_ = RobotState::INITIALIZING;
  detail_ = "Initialization in progress";
  return true;
}

bool SafetyStateMachine::markReady()
{
  if (robot_state_ != RobotState::INITIALIZING || estop_state_ != EstopState::NORMAL) {return false;}
  robot_state_ = RobotState::READY;
  detail_ = "Ready";
  return true;
}

bool SafetyStateMachine::beginPlanning()
{
  if (!motionPermitted()) {return false;}
  robot_state_ = RobotState::PLANNING;
  detail_ = "Planning";
  return true;
}

bool SafetyStateMachine::beginExecution()
{
  if (robot_state_ != RobotState::PLANNING || estop_state_ != EstopState::NORMAL) {return false;}
  robot_state_ = RobotState::EXECUTING;
  detail_ = "Executing";
  return true;
}

bool SafetyStateMachine::completeMotion()
{
  if ((robot_state_ != RobotState::EXECUTING && robot_state_ != RobotState::PLANNING) ||
    estop_state_ != EstopState::NORMAL) {return false;}
  robot_state_ = RobotState::READY;
  detail_ = "Ready";
  return true;
}

void SafetyStateMachine::setFault(std::string code, std::string message)
{
  fault_code_ = std::move(code);
  detail_ = std::move(message);
  robot_state_ = RobotState::FAULT;
}

void SafetyStateMachine::requestStop(std::string reason)
{
  detail_ = std::move(reason);
  estop_state_ = EstopState::STOP_REQUESTED;
  robot_state_ = RobotState::STOPPED;
}

bool SafetyStateMachine::acknowledgeStop()
{
  if (estop_state_ != EstopState::STOP_REQUESTED) {return false;}
  estop_state_ = EstopState::RESET_REQUIRED;
  detail_ = "Stop applied; operator reset required";
  return true;
}

bool SafetyStateMachine::reset(const std::string & operator_reason)
{
  if (operator_reason.empty()) {return false;}
  if (estop_state_ != EstopState::RESET_REQUIRED && robot_state_ != RobotState::FAULT) {return false;}
  estop_state_ = EstopState::NORMAL;
  robot_state_ = RobotState::INITIALIZING;
  fault_code_.clear();
  detail_ = "Reset accepted; initialization required: " + operator_reason;
  return true;
}

bool SafetyStateMachine::motionPermitted() const noexcept
{
  return robot_state_ == RobotState::READY && estop_state_ == EstopState::NORMAL;
}

const char * SafetyStateMachine::label(RobotState state) noexcept
{
  switch (state) {
    case RobotState::UNINITIALIZED: return "UNINITIALIZED";
    case RobotState::INITIALIZING: return "INITIALIZING";
    case RobotState::READY: return "READY";
    case RobotState::PLANNING: return "PLANNING";
    case RobotState::EXECUTING: return "EXECUTING";
    case RobotState::FAULT: return "FAULT";
    case RobotState::STOPPED: return "STOPPED";
  }
  return "UNKNOWN";
}

}  // namespace enterprise_arm_control
