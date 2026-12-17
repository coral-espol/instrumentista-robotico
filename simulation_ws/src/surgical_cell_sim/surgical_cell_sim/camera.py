"""Cámaras virtuales RGB monoculares en Gazebo (sin ROS, para poder probarlas).

Cada cámara es un modelo estático con un sensor `camera`. Gazebo mira hacia +x del camera_link
(x adelante, y izquierda, z arriba); el marco óptico de ROS (z adelante, x derecha, y abajo) cuelga de
él con rpy = (-pi/2, 0, -pi/2). Las imágenes salen con el `frame_id` del marco óptico.

No hay profundidad ni distorsión: ogre2 no renderiza el modelo de distorsión, así que CameraInfo lleva
distorsión cero y los intrínsecos de la calibración (con el punto principal real, no el centro).
"""
from __future__ import annotations

import math
import os
import re
from typing import Dict, List, Tuple

import yaml

NAME_RE = re.compile(r'^[a-z][a-z0-9_]*$')
OPTICAL_RPY = (-math.pi / 2.0, 0.0, -math.pi / 2.0)
MARKER_Z_M = 0.002          # los marcadores quedan 2 mm sobre la mesa, por encima de las zonas (1 mm)
MARKER_CELLS_MARGIN = 1     # margen blanco alrededor del marcador, en celdas

Vector = Tuple[float, float, float]


def default_camera_path() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('surgical_cell_sim'), 'config', 'camera.yaml')


# ------------------------------------------------------------------------------------ geometría
def rotation(rpy: Vector) -> List[List[float]]:
    """Matriz de rotación para rpy en la convención de URDF/SDF: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def quaternion(rpy: Vector) -> Tuple[float, float, float, float]:
    """(x, y, z, w) para rpy."""
    r, p, y = (v / 2.0 for v in rpy)
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def matrix_quaternion(rot) -> Tuple[float, float, float, float]:
    """(x, y, z, w) de una matriz de rotación 3x3 (método de Shepperd)."""
    trace = rot[0][0] + rot[1][1] + rot[2][2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        return ((rot[2][1] - rot[1][2]) / s, (rot[0][2] - rot[2][0]) / s,
                (rot[1][0] - rot[0][1]) / s, 0.25 * s)
    i = max(range(3), key=lambda k: rot[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + rot[i][i] - rot[j][j] - rot[k][k])
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (rot[j][i] + rot[i][j]) / s
    q[k] = (rot[k][i] + rot[i][k]) / s
    return (q[0], q[1], q[2], (rot[k][j] - rot[j][k]) / s)


def look_at_rpy(position: Vector, target: Vector) -> Vector:
    """rpy con roll 0 para que el eje x apunte de `position` a `target`; pitch positivo mira abajo."""
    dx, dy, dz = (t - p for t, p in zip(target, position))
    horizontal = math.hypot(dx, dy)
    if horizontal < 1e-9 and abs(dz) < 1e-9:
        raise ValueError('look_at coincide con la posición de la cámara')
    return (0.0, math.atan2(-dz, horizontal), math.atan2(dy, dx))


def optical_rotation(camera: Dict) -> List[List[float]]:
    """Rotación del marco óptico respecto a frame_id."""
    return matmul(rotation(camera['rpy']), rotation(OPTICAL_RPY))


def project(camera: Dict, point: Vector) -> Tuple[float, float, float]:
    """Píxel (u, v) y profundidad z de un punto de frame_id con el modelo ideal (sin distorsión)."""
    rot = optical_rotation(camera)
    d = [point[i] - camera['xyz'][i] for i in range(3)]
    x, y, z = (sum(rot[i][j] * d[i] for i in range(3)) for j in range(3))   # Rᵀ · d
    if z <= 0.0:
        raise ValueError('el punto está detrás de la cámara')
    s = camera['sensor']
    return s['fx'] * x / z + s['cx'], s['fy'] * y / z + s['cy'], z


def sees(camera: Dict, point: Vector, margin_px: float = 0.0) -> bool:
    s = camera['sensor']
    try:
        u, v, z = project(camera, point)
    except ValueError:
        return False
    return (margin_px <= u < s['width'] - margin_px and margin_px <= v < s['height'] - margin_px
            and s['near'] <= z <= s['far'])


# ------------------------------------------------------------------------------- configuración
def _vector(value, label: str, n: int = 3) -> Tuple[float, ...]:
    try:
        out = tuple(float(v) for v in value)
    except (TypeError, ValueError):
        raise ValueError(f'{label}: se esperaba una lista de números') from None
    if len(out) != n:
        raise ValueError(f'{label}: se esperaban {n} valores y hay {len(out)}')
    return out


def _sensor(base: Dict, extra: Dict, name: str) -> Dict:
    s = {**base, **(extra or {})}
    for key in ('width', 'height'):
        if int(s[key]) <= 0:
            raise ValueError(f'{name}: {key} debe ser positivo')
        s[key] = int(s[key])
    for key in ('fx', 'fy', 'near', 'far', 'rate_hz'):
        if float(s[key]) <= 0.0:
            raise ValueError(f'{name}: {key} debe ser positivo')
        s[key] = float(s[key])
    s['cx'], s['cy'] = float(s['cx']), float(s['cy'])
    if s['near'] >= s['far']:
        raise ValueError(f'{name}: near debe ser menor que far')
    if not (0.0 <= s['cx'] <= s['width'] and 0.0 <= s['cy'] <= s['height']):
        raise ValueError(f'{name}: el punto principal queda fuera de la imagen')
    return s


def load_cameras(path: str = '') -> Dict:
    """Lee y valida camera.yaml. Devuelve {'render_engine', 'frame_id', 'cameras': [...], 'markers'}."""
    with open(path or default_camera_path(), 'r', encoding='utf-8') as f:
        raw = yaml.safe_load(f)
    cameras, topics = [], set()
    for name, item in (raw.get('cameras') or {}).items():
        if not NAME_RE.match(str(name)):
            raise ValueError(f'nombre de cámara no válido: {name!r} (minúsculas, dígitos y _)')
        xyz = _vector(item['xyz'], f'{name}.xyz')
        if ('rpy' in item) == ('look_at' in item):
            raise ValueError(f'{name}: defina exactamente una de rpy o look_at')
        rpy = (_vector(item['rpy'], f'{name}.rpy') if 'rpy' in item
               else look_at_rpy(xyz, _vector(item['look_at'], f'{name}.look_at')))
        image_topic = item.get('image_topic', f'/{name}/image_raw')
        info_topic = item.get('info_topic', os.path.dirname(image_topic) + '/camera_info')
        for topic in (image_topic, info_topic):
            if not topic.startswith('/') or topic in topics:
                raise ValueError(f'{name}: tópico {topic!r} repetido o sin "/" inicial')
            topics.add(topic)
        cameras.append({
            'name': name, 'xyz': xyz, 'rpy': rpy,
            'link_frame': f'{name}_link', 'optical_frame': f'{name}_optical_frame',
            'image_topic': image_topic, 'info_topic': info_topic,
            'sensor': _sensor(raw['sensor'], {k: item[k] for k in raw['sensor'] if k in item}, name),
            'pole': item.get('pole'),
        })
    if not cameras:
        raise ValueError('camera.yaml no define ninguna cámara')
    markers = raw.get('markers') or {}
    if markers and float(markers.get('side_m', 0)) <= 0.0:
        raise ValueError('markers.side_m debe ser positivo')
    return {'render_engine': raw.get('render_engine', 'ogre2'), 'frame_id': raw['frame_id'],
            'cameras': cameras, 'markers': markers}


def tf_chain(config: Dict, camera: Dict) -> List[Dict]:
    """TF estáticas frame_id → camera_link → marco óptico."""
    return [
        {'parent': config['frame_id'], 'child': camera['link_frame'],
         'xyz': camera['xyz'], 'quat': quaternion(camera['rpy'])},
        {'parent': camera['link_frame'], 'child': camera['optical_frame'],
         'xyz': (0.0, 0.0, 0.0), 'quat': quaternion(OPTICAL_RPY)},
    ]


# ------------------------------------------------------------------------------------------ SDF
def _num(values) -> str:
    return ' '.join(f'{float(v):.8g}' for v in values)


def gz_info_topic(camera: Dict) -> str:
    """Gazebo publica CameraInfo junto a la imagen: <directorio del tópico>/camera_info."""
    return os.path.dirname(camera['image_topic']) + '/camera_info'


def camera_sdf(camera: Dict) -> str:
    s = camera['sensor']
    fov = 2.0 * math.atan(s['width'] / 2.0 / s['fx'])
    intrinsics = (f"<fx>{s['fx']:.10g}</fx><fy>{s['fy']:.10g}</fy><cx>{s['cx']:.10g}</cx>"
                  f"<cy>{s['cy']:.10g}</cy><s>0</s>")
    projection = (f"<p_fx>{s['fx']:.10g}</p_fx><p_fy>{s['fy']:.10g}</p_fy><p_cx>{s['cx']:.10g}</p_cx>"
                  f"<p_cy>{s['cy']:.10g}</p_cy><tx>0</tx><ty>0</ty>")
    return f"""    <model name="{camera['name']}">
      <static>true</static>
      <pose>{_num(camera['xyz'])} {_num(camera['rpy'])}</pose>
      <link name="camera_link">
        <visual name="cuerpo">
          <geometry><box><size>0.03 0.09 0.03</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <sensor name="camera" type="camera">
          <always_on>true</always_on>
          <update_rate>{s['rate_hz']:.8g}</update_rate>
          <topic>{camera['image_topic'].lstrip('/')}</topic>
          <gz_frame_id>{camera['optical_frame']}</gz_frame_id>
          <camera>
            <horizontal_fov>{fov:.10g}</horizontal_fov>
            <image><width>{s['width']}</width><height>{s['height']}</height><format>R8G8B8</format></image>
            <clip><near>{s['near']:.8g}</near><far>{s['far']:.8g}</far></clip>
            <lens><intrinsics>{intrinsics}</intrinsics><projection>{projection}</projection></lens>
          </camera>
        </sensor>
      </link>
    </model>
"""


def pole_sdf(camera: Dict, table_top_z: float) -> str:
    pole = camera.get('pole')
    if not pole:
        return ''
    length = camera['xyz'][2] - table_top_z
    if length <= 0.0:
        raise ValueError(f"{camera['name']}: la cámara está por debajo de la mesa")
    x, y = camera['xyz'][:2]
    return f"""    <model name="{camera['name']}_poste">
      <static>true</static>
      <pose>{_num((x, y, table_top_z + length / 2.0))} 0 0 0</pose>
      <link name="poste">
        <visual name="visual">
          <geometry><cylinder><radius>{float(pole['radius']):.6g}</radius><length>{length:.6g}</length></cylinder></geometry>
          <material><ambient>0.6 0.6 0.65 1</ambient><diffuse>0.6 0.6 0.65 1</diffuse></material>
        </visual>
      </link>
    </model>
"""


def marker_plane_size(markers: Dict, cells: int) -> float:
    """Lado del plano: el marcador (cuadro negro de `cells` celdas) más su margen blanco."""
    return float(markers['side_m']) * (cells + 2 * MARKER_CELLS_MARGIN) / cells


def marker_sdf(marker_id: int, xy, markers: Dict, table_top_z: float, texture: str, cells: int) -> str:
    size = marker_plane_size(markers, cells)
    return f"""    <model name="marcador_{marker_id}">
      <static>true</static>
      <pose>{xy[0]:.6g} {xy[1]:.6g} {table_top_z + MARKER_Z_M:.6g} 0 0 0</pose>
      <link name="marca">
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{size:.6g} {size:.6g}</size></plane></geometry>
          <material>
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
            <pbr><metal><albedo_map>{texture}</albedo_map></metal></pbr>
          </material>
        </visual>
      </link>
    </model>
"""


def marker_cells(dictionary: str) -> int:
    """Celdas por lado del cuadro negro (incluido su borde de una celda), p. ej. DICT_4X4_50 → 6."""
    found = re.match(r'^DICT_(\d)X\1_\d+$', dictionary)
    if found is None:
        raise ValueError(f'diccionario ArUco no soportado: {dictionary} (se admite DICT_NxN_k)')
    return int(found.group(1)) + 2


def write_marker_textures(markers: Dict, directory: str) -> Dict[int, str]:
    """PNG de cada marcador, con un margen blanco de una celda. Requiere cv2.aruco."""
    import cv2
    import numpy as np
    name = markers['dictionary']
    cells = marker_cells(name)
    if not hasattr(cv2, 'aruco') or not hasattr(cv2.aruco, name):
        raise RuntimeError('cv2.aruco no disponible o diccionario desconocido (opencv-contrib-python)')
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
    cell_px = 32
    pad = MARKER_CELLS_MARGIN * cell_px
    paths = {}
    for item in markers['items']:
        if hasattr(cv2.aruco, 'generateImageMarker'):
            image = cv2.aruco.generateImageMarker(dic, int(item['id']), cells * cell_px)
        else:       # OpenCV < 4.7 (el Python del sistema que usa `ros2 launch`)
            image = cv2.aruco.drawMarker(dic, int(item['id']), cells * cell_px)
        image = np.pad(image, pad, constant_values=255)
        path = os.path.join(directory, f"marcador_{int(item['id'])}.png")
        cv2.imwrite(path, image)
        paths[int(item['id'])] = path
    return paths


def markers_sdf(markers: Dict, table_top_z: float, textures: Dict[int, str]) -> str:
    if not markers:
        return ''
    cells = marker_cells(markers['dictionary'])
    return ''.join(marker_sdf(int(i['id']), i['xy'], markers, table_top_z, textures[int(i['id'])], cells)
                   for i in markers['items'])


def world_models(config: Dict, table_top_z: float, textures: Dict[int, str] = None) -> str:
    """<model> de cámaras, postes y marcadores para insertar en el mundo."""
    out = ''.join(camera_sdf(c) + pole_sdf(c, table_top_z) for c in config['cameras'])
    if config['markers'] and textures is not None:
        out += markers_sdf(config['markers'], table_top_z, textures)
    return out


def sensors_plugin(engine: str) -> str:
    return (f'    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
            f'<render_engine>{engine}</render_engine></plugin>\n')


# --------------------------------------------------------------------------------------- puente
def bridge_config(config: Dict) -> str:
    """YAML de ros_gz_bridge (parámetro config_file) con imagen y CameraInfo de cada cámara."""
    entries = []
    for c in config['cameras']:
        for ros, gz, ros_type, gz_type in (
                (c['image_topic'], c['image_topic'].lstrip('/'), 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
                (c['info_topic'], gz_info_topic(c).lstrip('/'), 'sensor_msgs/msg/CameraInfo',
                 'gz.msgs.CameraInfo')):
            entries.append({'ros_topic_name': ros, 'gz_topic_name': gz, 'ros_type_name': ros_type,
                            'gz_type_name': gz_type, 'direction': 'GZ_TO_ROS'})
    return yaml.safe_dump(entries, sort_keys=False)
