#include "enterprise_arm_hardware/arm_transport.hpp"

namespace enterprise_arm_hardware
{

bool NullTransport::configure(const std::string &, std::string & error)
{
  error = "No vendor transport is installed; refusing real-hardware configuration";
  return false;
}

bool NullTransport::activate(std::string & error)
{
  error = "NullTransport cannot activate physical drives";
  return false;
}

void NullTransport::deactivate() noexcept
{
}

bool NullTransport::read(HardwareState &, std::string & error) noexcept
{
  error = "NullTransport has no hardware state";
  return false;
}

bool NullTransport::write(const HardwareCommand &, std::string & error) noexcept
{
  error = "NullTransport rejects hardware commands";
  return false;
}

}  // namespace enterprise_arm_hardware
