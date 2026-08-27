#pragma once

#include <cstdint>
#include <string>

namespace enterprise_arm_control
{

enum class RobotState : std::uint8_t
{
  UNINITIALIZED = 0,
  INITIALIZING = 1,
  READY = 2,
  PLANNING = 3,
  EXECUTING = 4,
  FAULT = 5,
  STOPPED = 6
};

enum class EstopState : std::uint8_t
{
  NORMAL = 0,
  STOP_REQUESTED = 1,
  STOPPED = 2,
  RESET_REQUIRED = 3
};

class SafetyStateMachine
{
public:
  bool startInitialization();
  bool markReady();
  bool beginPlanning();
  bool beginExecution();
  bool completeMotion();
  void setFault(std::string code, std::string message);
  void requestStop(std::string reason);
  bool acknowledgeStop();
  bool reset(const std::string & operator_reason);

  [[nodiscard]] RobotState robotState() const noexcept {return robot_state_;}
  [[nodiscard]] EstopState estopState() const noexcept {return estop_state_;}
  [[nodiscard]] bool motionPermitted() const noexcept;
  [[nodiscard]] const std::string & faultCode() const noexcept {return fault_code_;}
  [[nodiscard]] const std::string & detail() const noexcept {return detail_;}
  [[nodiscard]] static const char * label(RobotState state) noexcept;

private:
  RobotState robot_state_{RobotState::UNINITIALIZED};
  EstopState estop_state_{EstopState::NORMAL};
  std::string fault_code_;
  std::string detail_{"Awaiting initialization"};
};

}  // namespace enterprise_arm_control
