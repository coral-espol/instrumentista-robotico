"""Límites de velocidad propios de la simulación (sin ROS, para poder probarlos)."""
from __future__ import annotations

import copy
from typing import Dict


def apply_velocity_limits(moveit_config: Dict, limits: Dict[str, float]) -> Dict:
    """Devuelve una copia de la configuración de MoveIt con las velocidades máximas reducidas."""
    out = copy.deepcopy(moveit_config)
    joints = out['robot_description_planning']['joint_limits']
    for name, value in limits.items():
        if name not in joints:
            raise KeyError(f'articulación desconocida en los límites de MoveIt: {name}')
        if float(value) <= 0.0:
            raise ValueError(f'límite de velocidad no positivo para {name}: {value}')
        joints[name]['has_velocity_limits'] = True
        joints[name]['max_velocity'] = min(float(value), float(joints[name].get('max_velocity', value)))
    return out
