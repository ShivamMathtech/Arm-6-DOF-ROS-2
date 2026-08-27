from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare('enterprise_arm_description')
    control_share = FindPackageShare('enterprise_arm_control')
    gazebo_share = FindPackageShare('enterprise_arm_gazebo')
    xacro_file = PathJoinSubstitution([
        description_share, 'urdf', 'enterprise_arm.urdf.xacro'])
    controllers = PathJoinSubstitution([control_share, 'config', 'controllers.yaml'])
    description = {'robot_description': Command([
        FindExecutable(name='xacro'), ' ', xacro_file,
        ' hardware_mode:=simulation controllers_file:=', controllers])}
    gz_mode = PythonExpression([
        "'-r -v 3' if '", LaunchConfiguration('gui'),
        "'.lower() == 'true' else '-r -s -v 3'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': [
            gz_mode, ' ', PathJoinSubstitution([gazebo_share, 'worlds', 'workcell.sdf'])
        ], 'on_exit_shutdown': 'true'}.items())
    spawn = Node(package='ros_gz_sim', executable='create', output='screen', arguments=[
        '-topic', 'robot_description', '-name', 'enterprise_arm_6dof',
        '-allow_renaming', 'false', '-x', '0', '-y', '0', '-z', '0'])
    spawners = TimerAction(period=4.0, actions=[
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '30']),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['arm_controller', '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '30']),
    ])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[description, {'use_sim_time': True}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_to_world', arguments=['0', '0', '0', '0', '0', '0',
                                             'map', 'world']),
        spawn,
        spawners,
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': PathJoinSubstitution([
                 gazebo_share, 'config', 'bridge.yaml'])}]),
    ])
