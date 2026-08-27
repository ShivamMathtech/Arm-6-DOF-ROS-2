"""Aggregates low-rate diagnostics without logging in the control loop."""

import os
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from sensor_msgs.msg import JointState

from enterprise_arm_interfaces.msg import ArmState, SafetyStatus


def memory_available_megabytes() -> float | None:
    try:
        for line in Path('/proc/meminfo').read_text().splitlines():
            if line.startswith('MemAvailable:'):
                return float(line.split()[1]) / 1024.0
    except OSError:
        return None
    return None


class DiagnosticsNode(Node):
    def __init__(self) -> None:
        super().__init__('arm_diagnostics')
        self.declare_parameter('publish_rate', 1.0)
        self.declare_parameter('joint_state_stale_seconds', 0.5)
        self._last_joint_state_time = None
        self._arm_state = None
        self._safety = None
        self.create_subscription(JointState, '/joint_states', self._joint_state, 10)
        self.create_subscription(ArmState, '/arm/state', self._arm_state_callback, 10)
        self.create_subscription(
            SafetyStatus, '/arm/safety_status', self._safety_callback, 10)
        self._publisher = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        period = 1.0 / max(0.1, self.get_parameter('publish_rate').value)
        self.create_timer(period, self._publish)

    def _joint_state(self, _message: JointState) -> None:
        self._last_joint_state_time = self.get_clock().now()

    def _arm_state_callback(self, message: ArmState) -> None:
        self._arm_state = message

    def _safety_callback(self, message: SafetyStatus) -> None:
        self._safety = message

    @staticmethod
    def _status(name, level, message, values=None):
        status = DiagnosticStatus(name=name, hardware_id='enterprise_arm_6dof',
                                  level=level, message=message)
        status.values = [KeyValue(key=str(key), value=str(value))
                         for key, value in (values or {}).items()]
        return status

    def _publish(self) -> None:
        now = self.get_clock().now()
        if self._last_joint_state_time is None:
            joint_age = float('inf')
        else:
            joint_age = (now - self._last_joint_state_time).nanoseconds / 1e9
        stale_limit = self.get_parameter('joint_state_stale_seconds').value
        joint_level = DiagnosticStatus.OK if joint_age <= stale_limit \
            else DiagnosticStatus.ERROR
        joint_message = 'Joint state current' if joint_level == 0 \
            else 'Joint state missing or stale'
        statuses = [self._status('enterprise_arm/joint_state', joint_level,
                                 joint_message, {'age_seconds': round(joint_age, 3)})]
        if self._arm_state is None:
            statuses.append(self._status('enterprise_arm/state', DiagnosticStatus.WARN,
                                         'Arm state not received'))
        else:
            level = DiagnosticStatus.OK if self._arm_state.motion_enabled \
                else DiagnosticStatus.WARN
            statuses.append(self._status('enterprise_arm/state', level,
                                         self._arm_state.state_label,
                                         {'fault_code': self._arm_state.fault_code or 'none'}))
        if self._safety is None:
            statuses.append(self._status('enterprise_arm/safety', DiagnosticStatus.WARN,
                                         'Safety status not received'))
        else:
            level = DiagnosticStatus.OK if self._safety.motion_permitted \
                else DiagnosticStatus.ERROR
            statuses.append(self._status('enterprise_arm/safety', level,
                                         self._safety.detail,
                                         {'estop_state': self._safety.estop_state,
                                          'controller_ok': self._safety.controller_ok}))
        available = memory_available_megabytes()
        load = os.getloadavg()[0] if hasattr(os, 'getloadavg') else 0.0
        statuses.append(self._status('enterprise_arm/host', DiagnosticStatus.OK,
                                     'Host metrics sampled',
                                     {'load_1m': round(load, 3),
                                      'memory_available_mb': round(available, 1)
                                      if available is not None else 'unknown'}))
        message = DiagnosticArray()
        message.header.stamp = now.to_msg()
        message.status = statuses
        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DiagnosticsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
