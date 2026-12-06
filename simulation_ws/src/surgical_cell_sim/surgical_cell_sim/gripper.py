"""Enganche del gripper personalizado al Lite 6 (sin ROS, para poder probarlo).

El robot oficial no se modifica: se genera un Xacro (y un SRDF) envolvente que incluye el robot
oficial y, después, la macro del gripper definida por quien lo diseña. Nada de la geometría del
gripper se define aquí.
"""
from __future__ import annotations

import copy
import os
import re
from typing import Dict, List
from xml.sax.saxutils import quoteattr

import yaml

PREFIX = ''     # el Lite 6 de la celda no usa prefijo
IDENTIFIER = re.compile(r'^[A-Za-z_][A-Za-z0-9_.\-]*$')
REQUIRED = ('xacro_file', 'macro', 'base_link')
CONTROL_TYPES = ('trajectory', 'parallel_gripper')
CONTROL_DEFAULTS = {'joint': '', 'mimic_joints': [], 'open_position': None, 'close_position': None,
                    'max_acceleration': None, 'position_gain': None, 'controller': 'gripper_controller', 'type': 'trajectory', 'tolerance': 0.002,
                    'add_ros2_control': True}
# Eslabones del Lite 6 con los que la base del gripper está en contacto por montaje.
MOUNT_LINKS = ('link6',)
GRIPPER_GROUP = 'gripper'      # grupo de planificación de MoveIt para la articulación actuada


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
    cfg['control'] = _load_control(cfg.get('control') or {})
    return cfg


def _load_control(raw: Dict) -> Dict:
    control = {**CONTROL_DEFAULTS, **raw}
    if control['type'] not in CONTROL_TYPES:
        raise ValueError(f"control.type debe ser uno de {CONTROL_TYPES}: {control['type']!r}")
    if control['joint']:
        for name in (control['joint'], control['controller'], *control['mimic_joints']):
            if not IDENTIFIER.match(str(name)):
                raise ValueError(f'nombre no válido en control: {name!r}')
        if control['joint'] in control['mimic_joints']:
            raise ValueError('control.joint no puede ser también mimic')
        if float(control['tolerance']) <= 0.0:
            raise ValueError('control.tolerance debe ser positiva')
        for key in ('open_position', 'close_position', 'max_acceleration'):
            if control[key] is not None:
                control[key] = float(control[key])
        if control['max_acceleration'] is not None and control['max_acceleration'] <= 0.0:
            raise ValueError('control.max_acceleration debe ser positiva')
        if control['position_gain'] is not None and float(control['position_gain']) <= 0.0:
            raise ValueError('control.position_gain debe ser positiva')
    return control


def control_enabled(cfg: Dict) -> bool:
    return bool((cfg.get('control') or {}).get('joint'))


def build_wrapper_xacro(cfg: Dict) -> str:
    """URDF envolvente: robot oficial + macro del gripper."""
    params = ' '.join(f'{k}={quoteattr(str(v))}' for k, v in cfg['macro_params'].items())
    return f"""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="lite6_con_gripper">
  <xacro:include filename="$(find xarm_description)/urdf/xarm_device.urdf.xacro"/>
  <xacro:include filename={quoteattr(str(cfg['xacro_file']))}/>
  <xacro:{cfg['macro']} {params}/>
{ros2_control_block(cfg)}</robot>
"""


def ros2_control_block(cfg: Dict) -> str:
    """<ros2_control> de la articulación actuada (el plugin es el mismo que usa el robot).

    La articulación `mimic` no tiene interfaz de comando; solo se expone su estado.
    """
    if not control_enabled(cfg) or not cfg['control']['add_ros2_control']:
        return ''
    control = cfg['control']
    mimic = ''.join(f'    <joint name={quoteattr(j)}><state_interface name="position"/>'
                    '<state_interface name="velocity"/></joint>\n' for j in control['mimic_joints'])
    return f"""  <ros2_control name={quoteattr('gripper_' + control['controller'])} type="system">
    <hardware><plugin>$(arg ros2_control_plugin)</plugin></hardware>
    <joint name={quoteattr(control['joint'])}>
      <command_interface name="position"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
{mimic}  </ros2_control>
"""


def controller_params(cfg: Dict) -> Dict:
    """Entradas para el archivo de parámetros de ros2_control (controller_manager y controlador)."""
    control = cfg['control']
    joint, tolerance = control['joint'], float(control['tolerance'])
    if control['type'] == 'trajectory':
        plugin = 'joint_trajectory_controller/JointTrajectoryController'
        params = {'joints': [joint], 'command_interfaces': ['position'],
                  'state_interfaces': ['position', 'velocity'],
                  'constraints': {'goal_time': 2.0, 'stopped_velocity_tolerance': 0.0,
                                  joint: {'trajectory': 0.0, 'goal': tolerance}},
                  'state_publish_rate': 25.0, 'action_monitor_rate': 10.0}
    else:
        plugin = 'parallel_gripper_action_controller/GripperActionController'
        params = {'joint': joint, 'goal_tolerance': tolerance, 'allow_stalling': True}
    return {'type': plugin, 'params': params}


def merge_controller_params(vendor: Dict, cfg: Dict) -> Dict:
    """Copia de los parámetros oficiales con el controlador del gripper añadido."""
    merged, name = copy.deepcopy(vendor), cfg['control']['controller']
    entry = controller_params(cfg)
    merged['controller_manager']['ros__parameters'][name] = {'type': entry['type']}
    merged[name] = {'ros__parameters': entry['params']}
    gain = cfg['control'].get('position_gain')
    if gain is not None:
        # Lo lee el plugin de Gazebo; solo afecta a articulaciones con comando de posición únicamente.
        merged.setdefault('gz_ros_control', {'ros__parameters': {}})['ros__parameters'][
            'position_proportional_gain'] = float(gain)
    return merged


def action_name(cfg: Dict) -> str:
    """Servidor de acción del controlador, respecto a su nombre."""
    control = cfg['control']
    suffix = 'follow_joint_trajectory' if control['type'] == 'trajectory' else 'gripper_cmd'
    return f"/{control['controller']}/{suffix}"


def add_moveit_controller(moveit_config: Dict, cfg: Dict) -> Dict:
    """Registra el gripper en MoveIt: controlador y límite de aceleración (devuelve una copia)."""
    control = cfg['control']
    result = copy.deepcopy(moveit_config)
    manager = result['moveit_simple_controller_manager']
    if control['type'] == 'trajectory':
        entry = {'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                 'joints': [control['joint']]}
    else:
        entry = {'type': 'ParallelGripperCommand', 'action_ns': 'gripper_cmd',
                 'joints': [control['joint']], 'command_joint': control['joint']}
    manager['controller_names'] = [*manager['controller_names'], control['controller']]
    manager[control['controller']] = entry
    if control.get('max_acceleration') is not None:
        # MoveIt exige un límite de aceleración para parametrizar el tiempo de la trayectoria.
        limits = result['robot_description_planning']['joint_limits'].setdefault(control['joint'], {})
        limits.update({'has_acceleration_limits': True, 'max_acceleration': control['max_acceleration']})
    return result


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
{rows}{_srdf_group(cfg)}</robot>
"""


def _srdf_group(cfg: Dict) -> str:
    """Grupo de MoveIt para la articulación actuada (las `mimic` la siguen) y sus estados."""
    if not control_enabled(cfg):
        return ''
    control = cfg['control']
    joint = quoteattr(control['joint'])
    text = f'  <group name="{GRIPPER_GROUP}"><joint name={joint}/></group>\n'
    for state, key in (('open', 'open_position'), ('close', 'close_position')):
        if control.get(key) is not None:
            text += (f'  <group_state name="{state}" group="{GRIPPER_GROUP}">'
                     f'<joint name={joint} value="{float(control[key]):.6g}"/></group_state>\n')
    return text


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
