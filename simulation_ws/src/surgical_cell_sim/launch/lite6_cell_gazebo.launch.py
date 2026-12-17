"""Lite 6 sobre la mesa de la celda en Gazebo Harmonic, con MoveIt 2 y RViz2.

    ros2 launch surgical_cell_sim lite6_cell_gazebo.launch.py [gui:=false] [rviz:=false] [moveit:=false]
        [object:=true] [object_file:=/ruta/objeto.yaml] [gripper:=true] [gripper_file:=/ruta/g.yaml]
        [cameras:=true] [camera_file:=/ruta/camera.yaml]

No usar a la vez que lite6_cell_fake.launch.py. No se conecta a hardware real.
"""
import os
from tempfile import NamedTemporaryFile, mkdtemp

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from uf_ros_lib.moveit_configs_builder import MoveItConfigsBuilder
from uf_ros_lib.uf_robot_utils import generate_ros2_control_params_temp_file
import yaml

from surgical_cell_sim.camera import (bridge_config, load_cameras, sensors_plugin, tf_chain,
                                      world_models, write_marker_textures)
from surgical_cell_sim.cell import load_cell
from surgical_cell_sim.gazebo import gz_commands, gz_executable, plugin_environment
from surgical_cell_sim.grasp_object import build_object_sdf, load_object
from surgical_cell_sim.gripper import (add_moveit_controller, build_wrapper_srdf,
                                       build_wrapper_xacro, control_enabled, load_gripper,
                                       merge_controller_params, resource_paths)
from surgical_cell_sim.guard import ensure_no_controller_running
from surgical_cell_sim.limits import apply_velocity_limits
from surgical_cell_sim.rviz import write_rviz_config
from surgical_cell_sim.world import STEP_S, build_world_sdf

MODEL_NAME = 'lite6'


def _write(prefix, suffix, text):
    with NamedTemporaryFile('w', prefix=prefix, suffix=suffix, delete=False) as f:
        f.write(text)
        return f.name


def launch_setup(context, *args, **kwargs):
    gripper = None      # configuración del gripper, solo con gripper:=true
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    engine = LaunchConfiguration('physics_engine').perform(context)

    cell = load_cell()
    models = ''
    if LaunchConfiguration('object').perform(context).lower() == 'true':
        object_file = LaunchConfiguration('object_file').perform(context)
        models = build_object_sdf(load_object(object_file), cell)

    cameras, sensors = None, ''
    if LaunchConfiguration('cameras').perform(context).lower() == 'true':
        cameras = load_cameras(LaunchConfiguration('camera_file').perform(context))
        textures = (write_marker_textures(cameras['markers'], mkdtemp(prefix='marcadores_'))
                    if cameras['markers'] else None)
        models += world_models(cameras, float(cell['table']['top_z']), textures)
        sensors = sensors_plugin(cameras['render_engine'])

    with NamedTemporaryFile('w', prefix='celda_', suffix='.sdf', delete=False) as f:
        f.write(build_world_sdf(cell, models, sensors))
        world = f.name

    if LaunchConfiguration('gripper').perform(context).lower() == 'true':
        gripper = load_gripper(LaunchConfiguration('gripper_file').perform(context) or '')

    # Controladores del fabricante, con el reloj y la frecuencia propios de la simulación.
    control_params = generate_ros2_control_params_temp_file(
        os.path.join(get_package_share_directory('xarm_controller'),
                     'config', 'lite6_controllers.yaml'),
        update_rate=round(1.0 / STEP_S), use_sim_time=True, robot_type='lite')
    if gripper and control_enabled(gripper):
        with open(control_params, 'r', encoding='utf-8') as f:
            merged = merge_controller_params(yaml.safe_load(f), gripper)
        control_params = _write('controladores_', '.yaml', yaml.safe_dump(merged))

    # Misma construcción de la descripción que usa MoveIt; solo cambia el plugin.
    builder = MoveItConfigsBuilder(
        context=context, controllers_name='fake_controllers',
        dof='6', robot_type='lite', limited='true', attach_to='world',
        ros2_control_plugin='gz_ros2_control/GazeboSimSystem',
        ros2_control_params=control_params,
    )
    resources = ''
    if gripper:
        # Xacro y SRDF envolventes: el robot oficial más el gripper del equipo en link_eef.
        builder.robot_description(file_path=_write('lite6_gripper_', '.urdf.xacro',
                                                   build_wrapper_xacro(gripper)))
        builder.robot_description_semantic(file_path=_write('lite6_gripper_', '.srdf.xacro',
                                                            build_wrapper_srdf(gripper)))
        resources = resource_paths()
    moveit_config = builder.to_moveit_configs().to_dict()
    if gripper and control_enabled(gripper):
        moveit_config = add_moveit_controller(moveit_config, gripper)
    description = {'robot_description': moveit_config['robot_description']}

    # Servidor y ventana sin shell intermedio; si uno termina, se apaga toda la simulación.
    gazebo = [ExecuteProcess(cmd=cmd, name=name, output='screen', on_exit=Shutdown(),
                             additional_env=plugin_environment(resources), sigterm_timeout='10')
              for name, cmd in zip(('gazebo', 'gazebo_gui'),
                                   gz_commands(gz_executable(), world, engine, gui))]

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', MODEL_NAME])
    # Los controladores se cargan cuando el robot ya está en el mundo.
    controllers = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', 'lite6_traj_controller',
                   *([gripper['control']['controller']] if gripper and control_enabled(gripper) else []),
                   '--controller-manager', '/controller_manager'])

    nodes = [
        *gazebo,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', parameters=[{'use_sim_time': True}, description]),
        spawn,
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
    ]
    if cameras:
        nodes += camera_actions(cameras)
    if LaunchConfiguration('moveit').perform(context).lower() == 'true':
        nodes += moveit_actions(context, moveit_config)
    return nodes


def camera_actions(cameras):
    """Puente Gazebo → ROS de imagen y CameraInfo, y las TF estáticas de cada cámara."""
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
                  output='screen',
                  parameters=[{'config_file': _write('camaras_', '.yaml', bridge_config(cameras))}])
    transforms = []
    for camera in cameras['cameras']:
        for tf in tf_chain(cameras, camera):
            x, y, z = (str(v) for v in tf['xyz'])
            qx, qy, qz, qw = (str(v) for v in tf['quat'])
            transforms.append(Node(
                package='tf2_ros', executable='static_transform_publisher', output='screen',
                name=f"tf_{tf['child']}",
                arguments=['--x', x, '--y', y, '--z', z, '--qx', qx, '--qy', qy, '--qz', qz,
                           '--qw', qw, '--frame-id', tf['parent'], '--child-frame-id', tf['child']]))
    return [bridge, *transforms]


def moveit_actions(context, moveit_config):
    share = get_package_share_directory('surgical_cell_sim')
    with open(os.path.join(share, 'config', 'gazebo.yaml'), 'r', encoding='utf-8') as f:
        limits = yaml.safe_load(f)['moveit_velocity_limits']
    limited = apply_velocity_limits(moveit_config, limits)
    # move_group y RViz2 oficiales, con el reloj de la simulación.
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('xarm_moveit_config'), 'launch', '_robot_moveit_common2.launch.py'])),
        launch_arguments={
            'moveit_config_dump': yaml.dump(limited),
            'use_sim_time': 'true',
            'show_rviz': LaunchConfiguration('rviz').perform(context),
            'rviz_config': write_rviz_config(),
        }.items())
    table = Node(package='surgical_cell_sim', executable='table_scene_node', output='screen',
                 parameters=[{'use_sim_time': True}])
    zones = Node(package='surgical_cell_sim', executable='zone_marker_node', output='screen',
                 parameters=[{'use_sim_time': True}])
    return [move_group, table, zones]


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=ensure_no_controller_running),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('moveit', default_value='true'),
        # Objeto de prueba (config/grasp_object.yaml u otro archivo con el mismo formato).
        DeclareLaunchArgument('object', default_value='false'),
        DeclareLaunchArgument('object_file', default_value=''),
        # Gripper del equipo (config/gripper.yaml u otro archivo): requiere su Xacro.
        DeclareLaunchArgument('gripper', default_value='false'),
        DeclareLaunchArgument('gripper_file', default_value=''),
        # Cámaras virtuales RGB monoculares (config/camera.yaml u otro archivo con el mismo formato).
        DeclareLaunchArgument('cameras', default_value='false'),
        DeclareLaunchArgument('camera_file', default_value=''),
        # Motor de física que usa el launch oficial de UFACTORY.
        DeclareLaunchArgument('physics_engine',
                              default_value='gz-physics-bullet-featherstone-plugin'),
        OpaqueFunction(function=launch_setup),
    ])
