from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    control_share = FindPackageShare('enterprise_arm_control')
    limits_file = PathJoinSubstitution([
        FindPackageShare('enterprise_arm_description'), 'config', 'joint_limits.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='enterprise_arm_control', executable='safety_supervisor',
             output='screen', parameters=[
                 PathJoinSubstitution([control_share, 'config', 'safety.yaml']),
                 {'use_sim_time': LaunchConfiguration('use_sim_time'),
                  'limits_file': limits_file}]),
    ])
