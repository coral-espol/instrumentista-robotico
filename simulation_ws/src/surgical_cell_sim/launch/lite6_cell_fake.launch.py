"""Demo oficial del Lite 6 (MoveIt 2 + RViz2 + fake hardware) con la mesa de la celda.

    ros2 launch surgical_cell_sim lite6_cell_fake.launch.py

No acepta IP de robot: no se conecta a hardware real.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    demo = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
        [FindPackageShare('xarm_moveit_config'), 'launch', 'lite6_moveit_fake.launch.py'])))
    table = Node(package='surgical_cell_sim', executable='table_scene_node', output='screen')
    return LaunchDescription([demo, table])
