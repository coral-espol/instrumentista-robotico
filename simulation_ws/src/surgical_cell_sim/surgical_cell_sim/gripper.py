"""Enganche del gripper personalizado al Lite 6 (sin ROS, para poder probarlo).

El robot oficial no se modifica: se genera un Xacro (y un SRDF) envolvente que incluye el robot
oficial y, después, la macro del gripper definida por quien lo diseña. Nada de la geometría del
gripper se define aquí.
"""
from __future__ import annotations

import os
import re
from typing import Dict, List
from xml.sax.saxutils import quoteattr

import yaml

PREFIX = ''     # el Lite 6 de la celda no usa prefijo
IDENTIFIER = re.compile(r'^[A-Za-z_][A-Za-z0-9_.\-]*$')
REQUIRED = ('xacro_file', 'macro', 'base_link')
# Eslabones del Lite 6 con los que la base del gripper está en contacto por montaje.
MOUNT_LINKS = ('link6',)


def default_gripper_path() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('surgical_cell_sim'), 'config', 'gripper.yaml')


def load_gripper(path: str = '') -> Dict:
    """Lee y valida la configuración; falla con un mensaje claro si falta algo por definir."""
    with open(path or default_gripper_path(), 'r', encoding='utf-8') as f:
        cfg = (yaml.safe_load(f) or {}).get('gripper') or {}
    missing = [key for key in REQUIRED if not str(cfg.get(key) or '').strip()]
    if missing:
        raise ValueError('gripper.yaml incompleto, falta: ' + ', '.join(missing)
                         + '. Se completa cuando exista el Xacro del gripper.')
    cfg.setdefault('macro_params', {})
    cfg.setdefault('parent_link', 'link_eef')
    cfg.setdefault('tcp_frame', '')
    cfg.setdefault('ignore_collisions', [])
    for key in ('macro', 'base_link', 'parent_link'):
        if not IDENTIFIER.match(str(cfg[key])):
            raise ValueError(f'gripper.{key} no es un nombre válido: {cfg[key]!r}')
    for key in cfg['macro_params']:
        if not IDENTIFIER.match(str(key)):
            raise ValueError(f'nombre de parámetro no válido en macro_params: {key!r}')
    for pair in cfg['ignore_collisions']:
        if len(pair) != 2:
            raise ValueError(f'ignore_collisions admite pares de eslabones: {pair!r}')
    return cfg


def build_wrapper_xacro(cfg: Dict) -> str:
    """URDF envolvente: robot oficial + macro del gripper."""
    params = ' '.join(f'{k}={quoteattr(str(v))}' for k, v in cfg['macro_params'].items())
    return f"""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="lite6_con_gripper">
  <xacro:include filename="$(find xarm_description)/urdf/xarm_device.urdf.xacro"/>
  <xacro:include filename={quoteattr(str(cfg['xacro_file']))}/>
  <xacro:{cfg['macro']} {params}/>
</robot>
"""


def collision_pairs(cfg: Dict) -> List[List[str]]:
    base = cfg['base_link']
    pairs = [[base, f'{PREFIX}{link}'] for link in (*MOUNT_LINKS, cfg['parent_link'])]
    return pairs + [list(p) for p in cfg['ignore_collisions']]


def build_wrapper_srdf(cfg: Dict) -> str:
    """SRDF envolvente: el oficial más los pares que se tocan por montaje."""
    rows = ''.join(f'  <disable_collisions link1={quoteattr(a)} link2={quoteattr(b)} '
                   'reason="Adjacent"/>\n' for a, b in collision_pairs(cfg))
    return f"""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="lite6_con_gripper_srdf">
  <xacro:include filename="$(find xarm_moveit_config)/srdf/xarm.srdf.xacro"/>
{rows}</robot>
"""


def resource_paths(environ=None) -> str:
    """GZ_SIM_RESOURCE_PATH con los `share` de ROS, para resolver mallas `package://`."""
    environ = os.environ if environ is None else environ
    shares = [os.path.join(p, 'share') for p in environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)
              if p]
    current = [p for p in environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep) if p]
    seen, merged = set(), []
    for path in current + shares:
        if path not in seen:
            seen.add(path)
            merged.append(path)
    return os.pathsep.join(merged)
