"""Publica la TF estática link_base → marco óptico de la cámara cenital (resultado del Paso 2A).

    ros2 launch surgical_assistant camera_tf.launch.py extrinsics_file:=/ruta/overhead_extrinsics.yaml

`extrinsics_file` es el YAML que escribe tools/calibrate_overhead_extrinsics.py. Si no se indica, usa
share/surgical_assistant/config/overhead_extrinsics.yaml (se instala al recompilar si el archivo está en config/).
El marco hijo es un marco ÓPTICO (x derecha, y abajo, z hacia adelante); el `frame_id` del driver de la cámara
debe coincidir con él, o bien hay que añadir una TF fija desde el marco del driver.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context, *args, **kwargs):
    path = os.path.expanduser(LaunchConfiguration('extrinsics_file').perform(context))
    if not os.path.isfile(path):
        raise RuntimeError(f'No existe extrinsics_file: {path}. Genera uno con '
                           'tools/calibrate_overhead_extrinsics.py --out ...')
    with open(path, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f)
    try:
        t, q = d['translation'], d['rotation_xyzw']
        parent, child = d['parent_frame'], d['child_frame']
        values = [t['x'], t['y'], t['z'], q['x'], q['y'], q['z'], q['w']]
    except (KeyError, TypeError) as exc:
        raise RuntimeError(f'{path}: YAML de extrínsecos inválido ({exc!r})')
    x, y, z, qx, qy, qz, qw = (str(float(v)) for v in values)
    return [Node(package='tf2_ros', executable='static_transform_publisher',
                 name='overhead_camera_static_tf', output='screen',
                 arguments=['--x', x, '--y', y, '--z', z, '--qx', qx, '--qy', qy, '--qz', qz, '--qw', qw,
                            '--frame-id', str(parent), '--child-frame-id', str(child)])]


def generate_launch_description():
    default = os.path.join(get_package_share_directory('surgical_assistant'), 'config',
                           'overhead_extrinsics.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('extrinsics_file', default_value=default,
                              description='YAML de calibrate_overhead_extrinsics.py'),
        OpaqueFunction(function=_spawn),
    ])
