#pragma once

#include <array>
#include <memory>
#include <string>

namespace enterprise_arm_hardware
{

constexpr std::size_t kArmJointCount = 6;
using JointArray = std::array<double, kArmJointCount>;

struct HardwareState
{
  JointArray position{};
  JointArray velocity{};
  JointArray effort{};
  bool emergency_stop{true};
  bool communication_ok{false};
};

struct HardwareCommand
{
  JointArray position{};
  JointArray velocity{};
  JointArray effort{};
};

class IArmTransport
{
public:
  virtual ~IArmTransport() = default;
  virtual bool configure(const std::string & endpoint, std::string & error) = 0;
  virtual bool activate(std::string & error) = 0;
  virtual void deactivate() noexcept = 0;
  virtual bool read(HardwareState & state, std::string & error) noexcept = 0;
  virtual bool write(const HardwareCommand & command, std::string & error) noexcept = 0;
  virtual bool emergencyStopActive() const noexcept = 0;
};

class NullTransport final : public IArmTransport
{
public:
  bool configure(const std::string &, std::string & error) override;
  bool activate(std::string & error) override;
  void deactivate() noexcept override;
  bool read(HardwareState &, std::string & error) noexcept override;
  bool write(const HardwareCommand &, std::string & error) noexcept override;
  bool emergencyStopActive() const noexcept override {return true;}
};

}  // namespace enterprise_arm_hardware
