from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, *, condition=None, arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare(package), 'launch', launch_file])),
        condition=condition,
        launch_arguments=(arguments or {}).items())


def generate_launch_description():
    mode = LaunchConfiguration('hardware_mode')
    use_sim_time = PythonExpression(["'", mode, "' == 'simulation'"])
    simulation_condition = IfCondition(use_sim_time)
    non_simulation_condition = UnlessCondition(use_sim_time)
    return LaunchDescription([
        DeclareLaunchArgument('hardware_mode', default_value='simulation',
                              description='simulation, mock, or real'),
        DeclareLaunchArgument('moveit', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('perception', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        include('enterprise_arm_gazebo', 'simulation.launch.py',
                condition=simulation_condition,
                arguments={'gui': LaunchConfiguration('gui')}),
        include('enterprise_arm_bringup', 'mock_control.launch.py',
                condition=non_simulation_condition,
                arguments={'hardware_mode': mode}),
        include('enterprise_arm_kinematics', 'kinematics.launch.py',
                arguments={'use_sim_time': use_sim_time}),
        include('enterprise_arm_control', 'control.launch.py',
                arguments={'use_sim_time': use_sim_time}),
        include('enterprise_arm_diagnostics', 'diagnostics.launch.py',
                arguments={'use_sim_time': use_sim_time}),
        include('enterprise_arm_perception', 'perception.launch.py',
                condition=IfCondition(LaunchConfiguration('perception')),
                arguments={'use_sim_time': use_sim_time}),
        include('enterprise_arm_moveit_config', 'moveit.launch.py',
                condition=IfCondition(LaunchConfiguration('moveit')),
                arguments={'hardware_mode': mode, 'use_sim_time': use_sim_time,
                           'rviz': LaunchConfiguration('rviz')}),
        include('enterprise_arm_motion', 'motion.launch.py',
                arguments={'use_sim_time': use_sim_time}),
    ])
