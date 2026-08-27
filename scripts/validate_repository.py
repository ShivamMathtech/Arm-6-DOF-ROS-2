#!/usr/bin/env python3
"""Deterministic source audit that does not require a ROS installation."""

from __future__ import annotations

import ast
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'src'
REQUIRED_PACKAGES = {
    'enterprise_arm_interfaces', 'enterprise_arm_description',
    'enterprise_arm_kinematics', 'enterprise_arm_control',
    'enterprise_arm_hardware', 'enterprise_arm_motion',
    'enterprise_arm_diagnostics', 'enterprise_arm_perception',
    'enterprise_arm_gazebo', 'enterprise_arm_moveit_config',
    'enterprise_arm_bringup', 'enterprise_arm_tools', 'enterprise_arm_tests'}
JOINT_NAMES = [f'joint_{index}' for index in range(1, 7)]


class Audit:
    def __init__(self) -> None:
        self.errors: list[str] = []
        self.checks = 0

    def require(self, condition: bool, message: str) -> None:
        self.checks += 1
        if not condition:
            self.errors.append(message)

    def run(self) -> int:
        self._packages()
        self._xml()
        self._python()
        self._limits()
        self._robot_model()
        self._interfaces()
        self._config()
        self._placeholders()
        if self.errors:
            print(f'AUDIT FAILED: {len(self.errors)} error(s) across {self.checks} checks')
            for error in self.errors:
                print(f' - {error}')
            return 1
        files = sum(1 for path in ROOT.rglob('*') if path.is_file())
        print(f'AUDIT PASSED: {self.checks} checks, {len(REQUIRED_PACKAGES)} packages, {files} files')
        return 0

    def _packages(self) -> None:
        found = {path.parent.name for path in SRC.glob('*/package.xml')}
        self.require(found == REQUIRED_PACKAGES,
                     f'package set differs: missing={REQUIRED_PACKAGES-found}, extra={found-REQUIRED_PACKAGES}')
        for manifest in SRC.glob('*/package.xml'):
            root = ET.parse(manifest).getroot()
            name = root.findtext('name')
            self.require(name == manifest.parent.name,
                         f'{manifest}: manifest name {name!r} mismatches directory')
            self.require((manifest.parent / 'CMakeLists.txt').exists() or
                         (manifest.parent / 'setup.py').exists(),
                         f'{name}: no build definition')

    def _xml(self) -> None:
        patterns = ('package.xml', '*.srdf', '*.sdf', '*.xml')
        paths = set()
        for pattern in patterns:
            paths.update(ROOT.rglob(pattern))
        for path in sorted(paths):
            try:
                ET.parse(path)
                self.require(True, f'{path}: XML parsed')
            except ET.ParseError as exc:
                self.require(False, f'{path}: invalid XML: {exc}')

    def _python(self) -> None:
        for path in ROOT.rglob('*.py'):
            try:
                ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
                self.require(True, f'{path}: Python parsed')
            except SyntaxError as exc:
                self.require(False, f'{path}: Python syntax error: {exc}')

    def _limits(self) -> None:
        limits_path = SRC / 'enterprise_arm_description/config/joint_limits.yaml'
        limits = yaml.safe_load(limits_path.read_text())['joint_limits']
        self.require(list(limits) == JOINT_NAMES, 'canonical limits must contain joint_1..joint_6 in order')
        for name in JOINT_NAMES:
            values = limits[name]
            self.require(values['min_position'] < values['max_position'], f'{name}: position range invalid')
            self.require(values['max_velocity'] > 0, f'{name}: velocity limit invalid')
            self.require(values['max_acceleration'] > 0, f'{name}: acceleration limit invalid')
            self.require(values['max_effort'] > 0, f'{name}: effort limit invalid')

    def _robot_model(self) -> None:
        joint_xacro = (SRC / 'enterprise_arm_description/urdf/joints/arm_joints.xacro').read_text()
        for name in JOINT_NAMES:
            self.require(f'name="{name}"' in joint_xacro, f'robot model omits {name}')
        self.require('tool0_fixed' in joint_xacro, 'robot model omits tool0 fixed joint')
        self.require('world_to_base' in joint_xacro, 'robot model omits world-to-base relationship')
        control_xacro = (SRC / 'enterprise_arm_description/urdf/ros2_control.xacro').read_text()
        for plugin in ('gz_ros2_control/GazeboSimSystem',
                       'mock_components/GenericSystem',
                       'enterprise_arm_hardware/RealArmHardware'):
            self.require(plugin in control_xacro, f'ros2_control mode omits {plugin}')

    def _interfaces(self) -> None:
        interface_dir = SRC / 'enterprise_arm_interfaces'
        self.require(len(list((interface_dir / 'msg').glob('*.msg'))) >= 6,
                     'fewer than six custom messages')
        self.require(len(list((interface_dir / 'srv').glob('*.srv'))) >= 5,
                     'fewer than five custom services')
        self.require(len(list((interface_dir / 'action').glob('*.action'))) == 3,
                     'expected three high-level actions')

    def _config(self) -> None:
        controller = yaml.safe_load((SRC / 'enterprise_arm_control/config/controllers.yaml').read_text())
        manager = controller['controller_manager']['ros__parameters']
        self.require('joint_state_broadcaster' in manager, 'joint state broadcaster missing')
        self.require('arm_controller' in manager, 'trajectory controller missing')
        srdf = ET.parse(SRC / 'enterprise_arm_moveit_config/config/enterprise_arm.srdf').getroot()
        groups = {node.attrib['name'] for node in srdf.findall('group')}
        self.require({'arm', 'tool'} <= groups, 'MoveIt arm/tool groups missing')
        world = ET.parse(SRC / 'enterprise_arm_gazebo/worlds/workcell.sdf').getroot()
        models = {model.attrib['name'] for model in world.findall('.//model')}
        self.require({'worktable', 'fixture', 'part_box', 'part_cylinder', 'safety_wall'} <= models,
                     'Gazebo workcell is incomplete')

    def _placeholders(self) -> None:
        prohibited_terms = ('TO' + 'DO', 'FIX' + 'ME', 'implementation ' + 'here')
        prohibited = re.compile(
            r'\b(' + '|'.join(re.escape(term) for term in prohibited_terms) +
            r'|pass\s*#\s*placeholder)\b', re.I)
        suffixes = {'.cpp', '.hpp', '.py', '.xacro', '.yaml', '.md'}
        for path in ROOT.rglob('*'):
            if path.is_file() and path.suffix in suffixes:
                match = prohibited.search(path.read_text(encoding='utf-8', errors='ignore'))
                self.require(match is None, f'{path}: prohibited placeholder {match.group(0)!r}' if match else '')


if __name__ == '__main__':
    sys.exit(Audit().run())
