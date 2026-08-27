#include <gtest/gtest.h>

#include "enterprise_arm_control/safety_state_machine.hpp"

using enterprise_arm_control::EstopState;
using enterprise_arm_control::RobotState;
using enterprise_arm_control::SafetyStateMachine;

TEST(SafetyStateMachine, NormalMotionCycle)
{
  SafetyStateMachine machine;
  EXPECT_TRUE(machine.startInitialization());
  EXPECT_TRUE(machine.markReady());
  EXPECT_TRUE(machine.motionPermitted());
  EXPECT_TRUE(machine.beginPlanning());
  EXPECT_TRUE(machine.beginExecution());
  EXPECT_TRUE(machine.completeMotion());
  EXPECT_EQ(machine.robotState(), RobotState::READY);
}

TEST(SafetyStateMachine, StopLatchesUntilReasonedReset)
{
  SafetyStateMachine machine;
  ASSERT_TRUE(machine.startInitialization());
  ASSERT_TRUE(machine.markReady());
  machine.requestStop("test stop");
  EXPECT_FALSE(machine.motionPermitted());
  EXPECT_TRUE(machine.acknowledgeStop());
  EXPECT_EQ(machine.estopState(), EstopState::RESET_REQUIRED);
  EXPECT_FALSE(machine.reset(""));
  EXPECT_TRUE(machine.reset("Area inspected"));
  EXPECT_TRUE(machine.markReady());
}
