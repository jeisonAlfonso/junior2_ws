# Simulacion completa del HoopBot en la cancha de baloncesto (Gazebo Harmonic + ROS 2 Jazzy).
#   ros2 launch hoopbot_description gazebo.launch.py
# Argumentos:
#   world:=<ruta .sdf>   por defecto worlds/cancha.sdf
#   canasta:=true|false  pone la canasta lanzadora bajo el aro del este
#   rviz:=true|false     abre RViz con el robot, los LiDAR y la camara
#   headless:=true       corre Gazebo sin ventana (solo el servidor)
#   x:= y:= yaw:=        donde aparece el robot
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PKG = 'hoopbot_description'

# Donde queda la canasta (bajo el aro del este, con la boca mirando a la cancha)
CANASTA_X, CANASTA_Y, CANASTA_YAW = '11.3', '0.0', '3.14159'


def generate_launch_description():
    share = get_package_share_directory(PKG)

    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'cancha.sdf')),
        DeclareLaunchArgument('canasta', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('x', default_value='-2.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    # Gazebo busca aqui las mallas (package://hoopbot_description/...) y los modelos de la cancha
    recursos = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'models')),
    ]

    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={'gz_args': ['-r -v 3 ',
                                     PythonExpression(["'-s --headless-rendering ' if '",
                                                       LaunchConfiguration('headless'), "' == 'true' else ''"]),
                                     LaunchConfiguration('world')],
                          'on_exit_shutdown': 'true'}.items())

    # ----------------------------- robot -----------------------------
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(share, 'urdf', 'hoopbot.urdf.xacro')]), value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', 'hoopbot', '-topic', 'robot_description',
                            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.002',
                            '-Y', LaunchConfiguration('yaw')])

    def spawner(nombre):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[nombre, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '60'])

    controladores = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[
        spawner('joint_state_broadcaster'),
        spawner('diff_drive_controller'),
        spawner('brazo_controller'),
        spawner('garra_controller'),
    ]))

    # ----------------------------- canasta -----------------------------
    canasta_description = ParameterValue(
        Command(['xacro ', os.path.join(share, 'urdf', 'canasta.urdf.xacro')]), value_type=str)

    rsp_canasta = Node(package='robot_state_publisher', executable='robot_state_publisher',
                       namespace='canasta', output='screen',
                       condition=IfCondition(LaunchConfiguration('canasta')),
                       parameters=[{'robot_description': canasta_description, 'use_sim_time': True,
                                    'frame_prefix': 'canasta/'}])

    spawn_canasta = Node(package='ros_gz_sim', executable='create', output='screen',
                         condition=IfCondition(LaunchConfiguration('canasta')),
                         arguments=['-name', 'canasta', '-topic', '/canasta/robot_description',
                                    '-x', CANASTA_X, '-y', CANASTA_Y, '-z', '0.002', '-Y', CANASTA_YAW])

    # La canasta no se mueve: su TF respecto a odom (donde arranco el robot) sale de donde
    # aparecen los dos. Vale si el robot aparece con yaw = 0.
    tf_canasta = Node(package='tf2_ros', executable='static_transform_publisher', output='screen',
                      condition=IfCondition(LaunchConfiguration('canasta')),
                      arguments=['--x', PythonExpression([CANASTA_X, ' - ', LaunchConfiguration('x')]),
                                 '--y', PythonExpression([CANASTA_Y, ' - ', LaunchConfiguration('y')]),
                                 '--yaw', CANASTA_YAW,
                                 '--frame-id', 'odom', '--child-frame-id', 'canasta/canasta_footprint'],
                      parameters=[{'use_sim_time': True}])

    # ----------------------------- puente Gazebo <-> ROS 2 -----------------------------
    puente = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(share, 'config', 'puente_gz.yaml'),
                               'use_sim_time': True}])

    # El Mid-360 aplanado a un LaserScan de 360 grados (/scan_360) para SLAM y Nav2. Solo toma
    # los puntos entre 0,25 y 2,5 m de alto: asi no ve el piso ni los balones, y deja por fuera
    # el propio robot (alcance minimo de 0,7 m, el brazo queda mas cerca).
    scan_360 = Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
                    name='scan_360', output='screen',
                    remappings=[('cloud_in', '/lidar3d/points'), ('scan', '/scan_360')],
                    parameters=[{'use_sim_time': True, 'target_frame': 'base_footprint',
                                 'min_height': 0.25, 'max_height': 2.5,
                                 'angle_min': -3.14159, 'angle_max': 3.14159,
                                 'angle_increment': 0.00698, 'scan_time': 0.1,
                                 'range_min': 0.7, 'range_max': 40.0, 'use_inf': True}])

    rviz = Node(package='rviz2', executable='rviz2', output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')),
                arguments=['-d', os.path.join(share, 'rviz', 'gazebo.rviz')],
                parameters=[{'use_sim_time': True}])

    return LaunchDescription(args + recursos + [
        gazebo, rsp, spawn, controladores, puente, scan_360,
        rsp_canasta, spawn_canasta, tf_canasta, rviz,
    ])
