from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='enterprise_arm_kinematics', executable='kinematics_node',
             name='arm_kinematics', output='screen', parameters=[
                 PathJoinSubstitution([FindPackageShare('enterprise_arm_kinematics'),
                                       'config', 'kinematics.yaml']),
                 {'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
