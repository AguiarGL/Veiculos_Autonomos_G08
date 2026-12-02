from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    predefinido = PathJoinSubstitution([FindPackageShare('lidar_percecao'), 'config', 'percecao.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=predefinido),
        Node(package='lidar_percecao', executable='percecao',
             parameters=[LaunchConfiguration('config')], output='screen'),
    ])
