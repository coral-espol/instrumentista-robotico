"""Objeto de prueba para el agarre en Gazebo (sin ROS, para poder probarlo).

Es una caja con valores provisionales; no representa un instrumento real.
"""
from __future__ import annotations

import math
import os
import re
from typing import Dict, List, Tuple

import yaml

from surgical_cell_sim.cell import zone_boxes

DROP_GAP_M = 0.001      # aparece 1 mm sobre la mesa y se asienta por gravedad


def default_object_path() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('surgical_cell_sim'),
                        'config', 'grasp_object.yaml')


def load_object(path: str = '') -> Dict:
    with open(path or default_object_path(), 'r', encoding='utf-8') as f:
        obj = yaml.safe_load(f)['object']
    size = [float(v) for v in obj['size']]
    if len(size) != 3 or min(size) <= 0.0:
        raise ValueError(f'object.size debe tener 3 valores positivos: {size}')
    if float(obj['mass']) <= 0.0:
        raise ValueError(f"object.mass debe ser positiva: {obj['mass']}")
    if float(obj['friction']) < 0.0:
        raise ValueError(f"object.friction no puede ser negativa: {obj['friction']}")
    return obj


def box_inertia(mass: float, size) -> Tuple[float, float, float]:
    """(ixx, iyy, izz) de una caja maciza de densidad uniforme, en su centro."""
    x, y, z = (float(v) for v in size)
    k = float(mass) / 12.0
    return k * (y * y + z * z), k * (x * x + z * z), k * (x * x + y * y)


def rest_pose(obj: Dict, cell: Dict) -> Tuple[float, float, float, float]:
    """(x, y, z, yaw) del centro del objeto apoyado en la mesa. Comprueba que quepa en la zona."""
    zones = {name: zone for name, zone, _, _ in zone_boxes(cell)}
    if obj['zone'] not in zones:
        raise ValueError(f"zona desconocida: {obj['zone']}")
    zone = zones[obj['zone']]
    length, width, height = (float(v) for v in obj['size'])
    yaw = math.radians(float(obj['yaw_deg']))
    x = sum(zone['x']) / 2.0 + float(obj['offset'][0])
    y = sum(zone['y']) / 2.0 + float(obj['offset'][1])
    # Semiancho de la huella del objeto girado, en cada eje.
    half_x = (abs(math.cos(yaw)) * length + abs(math.sin(yaw)) * width) / 2.0
    half_y = (abs(math.sin(yaw)) * length + abs(math.cos(yaw)) * width) / 2.0
    for axis, center, half in (('x', x, half_x), ('y', y, half_y)):
        low, high = zone[axis]
        if center - half < low - 1e-9 or center + half > high + 1e-9:
            raise ValueError(f"el objeto sobresale de {obj['zone']} en {axis}")
    z = float(cell['table']['top_z']) + height / 2.0
    return x, y, z, yaw


def build_object_sdf(obj: Dict, cell: Dict) -> str:
    """<model> dinámico, con la misma caja como visual y colisión."""
    x, y, z, yaw = rest_pose(obj, cell)
    size = ' '.join(f'{float(v):.6g}' for v in obj['size'])
    ixx, iyy, izz = box_inertia(obj['mass'], obj['size'])
    color = ' '.join(f'{float(v):.6g}' for v in obj['color']) + ' 1'
    mu = float(obj['friction'])
    return f"""    <model name="{obj['name']}">
      <pose>{x:.6g} {y:.6g} {z + DROP_GAP_M:.6g} 0 0 {yaw:.6g}</pose>
      <link name="cuerpo">
        <inertial>
          <mass>{float(obj['mass']):.6g}</mass>
          <inertia>
            <ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy><izz>{izz:.6g}</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="colision">
          <geometry><box><size>{size}</size></box></geometry>
          <surface><friction><ode><mu>{mu:.6g}</mu><mu2>{mu:.6g}</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>
"""


def parse_gz_model_pose(text: str) -> Tuple[Tuple[float, ...], Tuple[float, ...]]:
    """(xyz, rpy) de la salida de `gz model -m <modelo> -p`."""
    lines = text.splitlines()
    for i, line in enumerate(lines):
        if re.search(r'Pose \[ XYZ', line) and i + 2 < len(lines):
            rows = [tuple(float(v) for v in re.findall(r'-?\d+\.\d+(?:e-?\d+)?', lines[i + k]))
                    for k in (1, 2)]
            if all(len(r) == 3 for r in rows):
                return rows[0], rows[1]
    raise ValueError('la salida de gz no contiene la pose del modelo')


# Criterios provisionales de "reposo estable".
MAX_POSITION_ERROR_M = 0.002    # respecto a la pose prevista
MAX_DRIFT_M = 0.0005            # entre la primera muestra y cualquier otra
MAX_TILT_RAD = math.radians(1.0)


def evaluate_rest(samples: List, expected) -> Dict:
    """samples: [(xyz, rpy)]. expected: (x, y, z, yaw). Devuelve los peores valores y si cumple."""
    if len(samples) < 2:
        raise ValueError('se necesitan al menos dos muestras')
    result = {
        'error_posicion_m': max(math.dist(xyz, expected[:3]) for xyz, _ in samples),
        'deriva_m': max(math.dist(xyz, samples[0][0]) for xyz, _ in samples),
        'inclinacion_rad': max(max(abs(rpy[0]), abs(rpy[1])) for _, rpy in samples),
    }
    result['estable'] = (result['error_posicion_m'] <= MAX_POSITION_ERROR_M
                         and result['deriva_m'] <= MAX_DRIFT_M
                         and result['inclinacion_rad'] <= MAX_TILT_RAD)
    return result
