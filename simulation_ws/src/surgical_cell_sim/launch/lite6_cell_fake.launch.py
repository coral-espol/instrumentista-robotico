"""Demo oficial del Lite 6 (MoveIt 2 + RViz2 + fake hardware) con la mesa de la celda.

    ros2 launch surgical_cell_sim lite6_cell_fake.launch.py

No acepta IP de robot: no se conecta a hardware real.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from surgical_cell_sim.guard import ensure_no_controller_running
from surgical_cell_sim.rviz import write_rviz_config


def generate_launch_description():
    demo = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
        [FindPackageShare('xarm_moveit_config'), 'launch', 'lite6_moveit_fake.launch.py'])),
        launch_arguments={'rviz_config': write_rviz_config()}.items())
    table = Node(package='surgical_cell_sim', executable='table_scene_node', output='screen')
    zones = Node(package='surgical_cell_sim', executable='zone_marker_node', output='screen')
    return LaunchDescription([OpaqueFunction(function=ensure_no_controller_running),
                              demo, table, zones])
