# Navegacion en la cancha con Nav2 (AMCL sobre el mapa guardado + planner + MPPI).
#   ros2 launch hoopbot_description nav2.launch.py
# En RViz usa "2D Goal Pose" para mandarlo a un punto. El mapa es maps/cancha.yaml, hecho con
# slam.launch.py; el origen del mapa es donde aparece el robot (x:=-2.0 y:=0.0), por eso AMCL
# arranca en (0, 0). Si lo haces aparecer en otro lado, ubicalo con "2D Pose Estimate".
# Argumentos: map:=<ruta.yaml>  params_file:=<ruta.yaml>  rviz:=  canasta:=  headless:=  x:=  y:=
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('hoopbot_description')

    args = [
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'cancha.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'nav2.yaml')),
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

    nav2 = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py']),
        launch_arguments={'map': LaunchConfiguration('map'),
                          'params_file': LaunchConfiguration('params_file'),
                          'use_sim_time': 'true', 'autostart': 'true'}.items())

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', os.path.join(share, 'rviz', 'navegacion.rviz')],
                parameters=[{'use_sim_time': True}])

    return LaunchDescription(args + [simulacion, nav2, rviz])
