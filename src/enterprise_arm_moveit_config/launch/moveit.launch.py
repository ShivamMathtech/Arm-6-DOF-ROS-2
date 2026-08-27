from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    description_share = get_package_share_directory('enterprise_arm_description')
    moveit_config = (
        MoveItConfigsBuilder('enterprise_arm_6dof',
                             package_name='enterprise_arm_moveit_config')
        .robot_description(
            file_path=os.path.join(description_share, 'urdf',
                                   'enterprise_arm.urdf.xacro'),
            mappings={'hardware_mode': LaunchConfiguration('hardware_mode')})
        .robot_description_semantic(file_path='config/enterprise_arm.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path=os.path.join(description_share, 'config',
                                             'joint_limits.yaml'))
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs())
    common_parameters = [
        moveit_config.to_dict(),
        {'use_sim_time': LaunchConfiguration('use_sim_time')},
        {'planning_scene_monitor.publish_planning_scene': True,
         'planning_scene_monitor.publish_geometry_updates': True,
         'planning_scene_monitor.publish_state_updates': True,
         'planning_scene_monitor.publish_transforms_updates': True},
    ]
    return LaunchDescription([
        DeclareLaunchArgument('hardware_mode', default_value='simulation'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='moveit_ros_move_group', executable='move_group',
             output='screen', parameters=common_parameters),
        Node(package='rviz2', executable='rviz2', name='moveit_rviz', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(
                 get_package_share_directory('enterprise_arm_moveit_config'),
                 'rviz', 'moveit.rviz')],
             parameters=common_parameters),
    ])
