# MoveIt 2 del brazo del HoopBot sobre la simulacion de Gazebo.
#   ros2 launch hoopbot_moveit_config moveit.launch.py
# Abre Gazebo con la cancha (hoopbot_description/gazebo.launch.py), move_group y RViz con el
# panel MotionPlanning. En "Planning Group" elige "brazo", en "Goal State" una pose
# (transportar, recoger_cerca, recoger_lejos, depositar, plegado) o arrastra la esfera del balon,
# y dale "Plan & Execute": la trayectoria la ejecuta el brazo_controller en Gazebo.
# Argumentos: canasta:= headless:= x:= y:= (los de gazebo.launch.py)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    desc = get_package_share_directory('hoopbot_description')
    share = get_package_share_directory('hoopbot_moveit_config')

    args = [
        DeclareLaunchArgument('canasta', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('x', default_value='-2.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
    ]

    moveit_config = (
        MoveItConfigsBuilder('hoopbot', package_name='hoopbot_moveit_config')
        .robot_description(file_path=os.path.join(desc, 'urdf', 'hoopbot.urdf.xacro'))
        .robot_description_semantic(file_path='config/hoopbot.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )

    simulacion = IncludeLaunchDescription(
        os.path.join(desc, 'launch', 'gazebo.launch.py'),
        launch_arguments={'rviz': 'false', 'canasta': LaunchConfiguration('canasta'),
                          'headless': LaunchConfiguration('headless'),
                          'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y')}.items())

    move_group = Node(package='moveit_ros_move_group', executable='move_group', output='screen',
                      parameters=[moveit_config.to_dict(), {'use_sim_time': True}])

    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(share, 'config', 'moveit.rviz')],
                parameters=[moveit_config.robot_description,
                            moveit_config.robot_description_semantic,
                            moveit_config.robot_description_kinematics,
                            moveit_config.planning_pipelines,
                            moveit_config.joint_limits,
                            {'use_sim_time': True}])

    return LaunchDescription(args + [simulacion, move_group, rviz])
