from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode = LaunchConfiguration('hardware_mode')
    description_share = FindPackageShare('enterprise_arm_description')
    controllers = PathJoinSubstitution([
        FindPackageShare('enterprise_arm_control'), 'config', 'controllers.yaml'])
    xacro_file = PathJoinSubstitution([
        description_share, 'urdf', 'enterprise_arm.urdf.xacro'])
    description = {'robot_description': Command([
        FindExecutable(name='xacro'), ' ', xacro_file, ' hardware_mode:=', mode,
        ' controllers_file:=', controllers])}
    return LaunchDescription([
        DeclareLaunchArgument('hardware_mode', default_value='mock'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[description, {'use_sim_time': False}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_to_world', arguments=['0', '0', '0', '0', '0', '0',
                                             'map', 'world']),
        Node(package='controller_manager', executable='ros2_control_node',
             output='screen', parameters=[description, controllers,
                                          {'use_sim_time': False}]),
        TimerAction(period=2.0, actions=[
            Node(package='controller_manager', executable='spawner',
                 arguments=['joint_state_broadcaster']),
            Node(package='controller_manager', executable='spawner',
                 arguments=['arm_controller']),
        ]),
    ])
