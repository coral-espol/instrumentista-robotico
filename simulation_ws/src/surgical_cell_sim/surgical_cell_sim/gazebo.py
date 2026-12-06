"""Arranque de Gazebo como procesos que el launch puede cerrar directamente.

ros_gz_sim/gz_sim.launch.py lo ejecuta a través de un shell. Al cerrar RViz2, la señal de apagado
se quedaba en ese shell y el servidor y la ventana de Gazebo seguían en ejecución. Aquí servidor y
ventana son dos procesos independientes, sin shell, y cada uno recibe la señal.
"""
from __future__ import annotations

import os
import shutil
from typing import List

GZ_VERSION = '8'     # Gazebo Harmonic


def gz_commands(gz: str, world: str, engine: str, gui: bool) -> List[List[str]]:
    version = ['--force-version', GZ_VERSION]
    server = ['ruby', gz, 'sim', '-s', '-r', '-v', '3', world, '--physics-engine', engine, *version]
    commands = [server]
    if gui:
        commands.append(['ruby', gz, 'sim', '-g', '-v', '3', *version])
    return commands


def gz_executable() -> str:
    path = shutil.which('gz')
    if path is None:
        raise RuntimeError('No se encontró el comando gz: cargue /opt/ros/jazzy/setup.bash')
    return path


def plugin_environment(resources: str = '') -> dict:
    """Permite que Gazebo encuentre gz_ros2_control (lo mismo que hace gz_sim.launch.py).

    resources: valor de GZ_SIM_RESOURCE_PATH, solo si se pasa (mallas `package://` del gripper).
    """
    paths = [os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''), os.environ.get('LD_LIBRARY_PATH', '')]
    env = {'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(p for p in paths if p)}
    if resources:
        env['GZ_SIM_RESOURCE_PATH'] = resources
    return env
