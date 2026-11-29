# SLAM en la cancha con slam_toolbox (online, asincrono).
#   ros2 launch hoopbot_description slam.launch.py
# Abre la simulacion (gazebo.launch.py), slam_toolbox con config/slam.yaml y RViz con el mapa.
# Maneja el robot con teleop para hacer el mapa y guardalo con:
#   ros2 run nav2_map_server map_saver_cli -f ~/junior2_ws/src/hoopbot_description/maps/cancha
# Argumentos: los mismos de gazebo.launch.py (x:= y:= canasta:= headless:=) y rviz:=true|false
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    share = get_package_share_directory('hoopbot_description')

    args = [
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('canasta', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('x', default_value='-2.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
    ]

    simulacion = IncludeLaunchDescription(
        os.path.join(share, 'launch', 'gazebo.launch.py'),
        launch_arguments={'rviz': 'false', 'canasta': LaunchConfiguration('canasta'),
                          'headless': LaunchConfiguration('headless'),
                          'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y')}.items())

    # slam_toolbox es un nodo con ciclo de vida: el lifecycle_manager de Nav2 lo configura y lo
    # activa (el evento de activacion del launch de slam_toolbox a veces se pierde si Gazebo tarda).
    slam = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                         name='slam_toolbox', namespace='', output='screen',
                         parameters=[os.path.join(share, 'config', 'slam.yaml'), {'use_sim_time': True}])

    activar = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                   name='lifecycle_manager_slam', output='screen',
                   parameters=[{'use_sim_time': True, 'autostart': True,
                                'node_names': ['slam_toolbox'], 'bond_timeout': 0.0}])

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', os.path.join(share, 'rviz', 'navegacion.rviz')],
                parameters=[{'use_sim_time': True}])

    return LaunchDescription(args + [simulacion, slam, activar, rviz])
