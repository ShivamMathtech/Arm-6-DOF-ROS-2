from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware_mode = LaunchConfiguration('hardware_mode')
    xacro_file = PathJoinSubstitution([
        FindPackageShare('enterprise_arm_description'), 'urdf', 'enterprise_arm.urdf.xacro'])
    robot_description = {
        'robot_description': Command([
            FindExecutable(name='xacro'), ' ', xacro_file,
            ' hardware_mode:=', hardware_mode])}
    return LaunchDescription([
        DeclareLaunchArgument('hardware_mode', default_value='mock',
                              description='mock, simulation, or real'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[robot_description, {
                 'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
