from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        Node(package='enterprise_arm_motion', executable='motion_server',
             output='screen', parameters=[
                 PathJoinSubstitution([FindPackageShare('enterprise_arm_motion'),
                                       'config', 'motion.yaml']),
                 {'use_sim_time': LaunchConfiguration('use_sim_time', default='true')}]),
    ])
