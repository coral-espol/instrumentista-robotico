"""Mundo de Gazebo generado desde cell.yaml (sin ROS, para poder probarlo).

El origen del mundo coincide con link_base: el robot queda fijo en (0, 0, 0).
No hay suelo: la altura de la mesa sobre el piso aún no está definida.
"""
from __future__ import annotations

from typing import Dict

from surgical_cell_sim.cell import table_box, zone_boxes

WORLD_NAME = 'celda'
STEP_S = 0.001      # paso de física; coincide con los 1000 Hz del controlador en Gazebo


def _zone_sdf(name, zone, size, center) -> str:
    """Marca plana sin colisión: se ve en Gazebo pero no interactúa con la física."""
    color = ' '.join(f'{float(v):.6g}' for v in zone['color']) + ' 1'
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{' '.join(f'{v:.6g}' for v in center)} 0 0 0</pose>
      <link name="marca">
        <visual name="visual">
          <geometry><box><size>{' '.join(f'{v:.6g}' for v in size)}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>
"""


def build_world_sdf(cell: Dict, extra_models: str = '', sensors_plugin: str = '') -> str:
    """extra_models: elementos <model> adicionales (p. ej. el objeto de prueba).

    sensors_plugin: <plugin> del sistema de sensores, solo si hay cámaras.
    """
    table = cell['table']
    size, center = table_box(table)
    size_txt = ' '.join(f'{v:.6g}' for v in size)
    pose_txt = ' '.join(f'{v:.6g}' for v in center) + ' 0 0 0'
    zones = ''.join(_zone_sdf(*z) for z in zone_boxes(cell))
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{WORLD_NAME}">
    <gravity>0 0 -9.81</gravity>
    <physics name="paso_fijo" type="ignored">
      <max_step_size>{STEP_S}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
{sensors_plugin}    <light type="directional" name="luz">
      <pose>0 0 3 0 0 0</pose>
      <direction>-0.3 0.2 -1</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
    </light>
    <model name="{table['id']}">
      <static>true</static>
      <pose>{pose_txt}</pose>
      <link name="tablero">
        <collision name="colision">
          <geometry><box><size>{size_txt}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{size_txt}</size></box></geometry>
          <material><ambient>0.45 0.55 0.6 1</ambient><diffuse>0.45 0.55 0.6 1</diffuse></material>
        </visual>
      </link>
    </model>
{zones}{extra_models}  </world>
</sdf>
"""
