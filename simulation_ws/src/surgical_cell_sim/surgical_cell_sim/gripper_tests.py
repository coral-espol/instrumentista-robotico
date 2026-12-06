"""Batería de las 9 pruebas del gripper en Gazebo, con informe.

    ros2 run surgical_cell_sim gripper_tests [--config gripper.yaml] [--output DIR]

Requiere `lite6_cell_gazebo.launch.py gripper:=true` (con `gripper.control` definido para las
pruebas 3 y 4). Ejecuta las pruebas que no dependen de la geometría del gripper (1-4) y deja
las 5-9 como PENDIENTE con sus requisitos y criterios de aceptación: se ejecutarán con el gripper
real. Un PENDIENTE no es un aprobado: el gripper del proyecto sigue sin estar integrado.
"""
import argparse
import datetime
import math
import os
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rcl_interfaces.srv import GetParameters
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from surgical_cell_sim.gripper import control_enabled, load_gripper
from surgical_cell_sim.gripper_check import (TCP_MAX_M, TCP_PREFERRED_M, Description, expanded_urdf,
                                             mimic_relations)
from surgical_cell_sim.gripper_command import GripperCommander
from surgical_cell_sim.grasp_tests import NAMES, load_criteria, pending_text
from surgical_cell_sim.verify_gripper_control import open_close_steps

PASS, FAIL, WARN, PENDING = 'PASA', 'FALLA', 'ADVERTENCIA', 'PENDIENTE'
MOUNT_TOLERANCE_M = 0.001


class Battery(GripperCommander):
    def __init__(self, cfg):
        super().__init__(cfg)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.controllers = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.description = self.create_client(GetParameters, '/robot_state_publisher/get_parameters')

    def call(self, client, request, timeout=10.0):
        if not self.spin_until(client.service_is_ready, timeout):
            return None
        future = client.call_async(request)
        return future.result() if self.spin_until(future.done, timeout) else None

    def transform(self, parent, child, timeout=10.0):
        """Traslación del marco `child` en el marco `parent`."""
        self.spin_until(lambda: self.tf.can_transform(parent, child, Time()), timeout)
        t = self.tf.lookup_transform(parent, child, Time()).transform.translation
        return (t.x, t.y, t.z)


def test_1(node, cfg):
    control, problems = cfg['control'], []
    if control_enabled(cfg):
        response = node.call(node.controllers, ListControllers.Request())
        states = {c.name: c.state for c in response.controller} if response else {}
        if states.get(control['controller']) != 'active':
            problems.append(f"controlador {control['controller']}: {states.get(control['controller'], 'ausente')}")
        missing = [j for j in (control['joint'], *control['mimic_joints']) if j not in node.positions]
        if missing:
            problems.append('sin estado en /joint_states: ' + ', '.join(missing))
    response = node.call(node.description, GetParameters.Request(names=['robot_description']))
    text = response.values[0].string_value if response and response.values else ''
    for link in (cfg['base_link'], 'link6'):
        if f'name="{link}"' not in text:
            problems.append(f'robot_description sin el eslabón {link}')
    detail = '; '.join(problems) or ('gripper en robot_description' + (
        f", controlador {control['controller']} activo, estados presentes" if control_enabled(cfg) else
        ' (sin control definido: solo se comprobó la descripción)'))
    return (FAIL if problems else PASS), detail


def test_2(node, cfg, urdf):
    parent, base, tcp = cfg['parent_link'], cfg['base_link'], cfg['tcp_frame']
    matrix = urdf.transform(parent, base)
    expected = tuple(matrix[i][3] for i in range(3))
    live = node.transform(parent, base)
    error = math.dist(expected, live)
    status, detail = (PASS if error <= MOUNT_TOLERANCE_M else FAIL), (
        f'base a {error * 1000:.2f} mm de lo que dice el URDF (tolerancia {1000 * MOUNT_TOLERANCE_M:.0f} mm)')
    if tcp:
        distance = math.dist((0.0, 0.0, 0.0), node.transform(parent, tcp))
        low, high = TCP_PREFERRED_M
        detail += f'; {parent} -> {tcp}: {100 * distance:.1f} cm (preferible {100 * low:.0f}-{100 * high:.0f} cm)'
        if status == PASS and not low <= distance <= high:
            status = WARN
            detail += f', fuera del rango preferible' + (', sobre el máximo preliminar' if distance > TCP_MAX_M else '')
    return status, detail


def run_battery(node, cfg, duration):
    urdf = Description(expanded_urdf(cfg))
    control = cfg['control']
    rows = []
    rows.append((1, 'carga del gripper con el Lite 6', *test_1(node, cfg)))
    rows.append((2, 'comprobación del montaje', *test_2(node, cfg, urdf)))
    if control_enabled(cfg) and control['open_position'] is not None and control['close_position'] is not None:
        relations = mimic_relations(urdf, control['mimic_joints'])
        results = list(open_close_steps(node, cfg, relations, duration))
        for number, names in ((3, ('3. abrir', '3b. abrir de nuevo')), (4, ('4. cerrar',))):
            # el seguimiento del mimic se asocia a la orden que lo precede
            checks, current = [], None
            for name, ok, detail in results:
                current = name if not name.startswith('   ') else current
                if current in names:
                    checks.append((name, ok, detail))
            rows.append((number, 'abrir' if number == 3 else 'cerrar',
                         PASS if all(ok for _, ok, _ in checks) else FAIL,
                         '; '.join(f"{n.strip()}: {'ok' if ok else 'FALLA'} ({d})" for n, ok, d in checks)))
    else:
        for number, name in ((3, 'abrir'), (4, 'cerrar')):
            rows.append((number, name, PENDING, 'falta gripper.control (joint, open_position, close_position)'))
    criteria = load_criteria()
    for number in range(5, 10):
        rows.append((number, NAMES[number], PENDING, pending_text(number, criteria)))
    return rows


def markdown(rows, cfg):
    control = cfg['control']
    lines = [f"# Batería del gripper — {datetime.datetime.now():%Y-%m-%d %H:%M}", '',
             f"Controlador: {control['type'] if control_enabled(cfg) else 'sin definir'}. "
             f"Base: `{cfg['base_link']}` sobre `{cfg['parent_link']}`.", '',
             '| # | Prueba | Estado | Detalle / requisitos y criterio |', '|---|---|---|---|']
    lines += [f'| {n} | {name} | {state} | {detail} |' for n, name, state, detail in rows]
    done = sum(r[2] == PASS or r[2] == WARN for r in rows)
    lines += ['', f"Ejecutadas con resultado favorable: {done}/9. Fallas: {sum(r[2] == FAIL for r in rows)}. "
              f"Pendientes: {sum(r[2] == PENDING for r in rows)}."]
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='')
    parser.add_argument('--duration', type=float, default=2.0)
    parser.add_argument('--output', default='', help='carpeta donde guardar el informe Markdown')
    args = parser.parse_args()
    cfg = load_gripper(args.config)
    rclpy.init()
    node = Battery(cfg)
    try:
        if control_enabled(cfg) and not node.ready():
            print('No hay servidor de acción o estado del gripper: ¿está la simulación con gripper:=true?')
            return 1
        rows = run_battery(node, cfg, args.duration)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    for number, name, state, detail in rows:
        print(f'[{state:<11}] {number}. {name}  {detail[:150]}')
    report = markdown(rows, cfg)
    if args.output:
        os.makedirs(args.output, exist_ok=True)
        path = os.path.join(args.output, f'{datetime.datetime.now():%Y%m%d_%H%M%S}_gripper.md')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(report)
        print('Informe:', path)
    failed = sum(r[2] == FAIL for r in rows)
    print(f'Resultado: {failed} fallas; el gripper del proyecto NO está integrado mientras queden pruebas pendientes'
          if any(r[2] == PENDING for r in rows) else f'Resultado: {failed} fallas')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
