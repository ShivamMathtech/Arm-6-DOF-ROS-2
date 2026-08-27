from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    system = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare('enterprise_arm_bringup'),
                              'launch', 'full_system.launch.py'])),
        launch_arguments={'hardware_mode': 'simulation', 'gui': 'false',
                          'rviz': 'false', 'perception': 'false'}.items())
    probes = TimerAction(period=15.0, actions=[
        ExecuteProcess(cmd=['ros2', 'node', 'list'], output='screen'),
        ExecuteProcess(cmd=['ros2', 'control', 'list_controllers'], output='screen'),
        ExecuteProcess(cmd=['ros2', 'topic', 'echo', '/joint_states', '--once'],
                       output='screen'),
        ExecuteProcess(cmd=['ros2', 'service', 'call', '/arm/compute_fk',
                            'enterprise_arm_interfaces/srv/ComputeFK',
                            '{joint_positions: [0.0, -0.6, 1.1, 0.0, 0.7, 0.0]}'],
                       output='screen'),
    ])
    return LaunchDescription([system, probes])
