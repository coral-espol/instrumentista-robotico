#!/usr/bin/env python3
"""Pruebas repetibles de la celda con MoveIt 2, en Gazebo o con fake hardware. Nunca en el robot real.

    ros2 run surgical_cell_sim cell_tests --repeat 3 --output resultados

Registra objetivo, resultado de planificación y de ejecución, posición alcanzada y error en un
archivo CSV, con un resumen en Markdown. «Planificación» no mueve el robot; «ejecución simulada» sí
mueve el simulado. Nada de esto describe el comportamiento del robot físico.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import subprocess
import sys
import threading
import time
from datetime import datetime

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import PlanningSceneComponents, RobotState
from moveit_msgs.srv import GetPlanningScene, GetPositionIK, GetStateValidity
from rcl_interfaces.srv import GetParameters
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

from surgical_cell_sim.cell import load_cell
from surgical_cell_sim.targets import (HEIGHTS, parse_gz_link_position, summarize, zone_targets)
from surgical_cell_sim.verify_motion import JOINTS, MODES, Verifier, tool_down

POS_TOL_MM = 5.0
JOINT_TOL = 0.02
SCALES = (0.2, 0.5, 1.0)
FIELDS = ['repeticion', 'tipo', 'prueba', 'caso', 'correcta', 'escala', 'objetivo', 'alcanzado',
          'error_mm', 'error_orientacion_grados', 'error_gazebo_mm', 'error_articular_rad',
          'duracion_s', 'velocidad_max_rad_s', 'seguimiento_max_rad', 'detalle']


class CellTests(Verifier):
    def __init__(self):
        super().__init__()
        self.controllers = self.create_client(ListControllers, 'controller_manager/list_controllers')
        self.track = 0.0
        self.create_subscription(JointTrajectoryControllerState, '/lite6_traj_controller/controller_state',
                                 self.on_controller, 50)
        self.rows, self.rep, self.gazebo = [], 1, False

    def on_controller(self, msg):
        self.track = max([self.track] + [abs(e) for e in msg.error.positions])

    # ------------------------------------------------------------- registro
    def record(self, kind, test, case, ok, **data):
        row = {k: '' for k in FIELDS}
        row.update(repeticion=self.rep, tipo=kind, prueba=test, caso=case, correcta=bool(ok), **data)
        self.rows.append(row)
        extra = ' '.join(f'{k}={data[k]}' for k in ('escala', 'error_mm', 'error_articular_rad',
                                                    'velocidad_max_rad_s', 'detalle') if data.get(k) not in (None, ''))
        print(f'[{"PASA " if ok else "FALLA"}] r{self.rep} {test} · {case}  {extra}', flush=True)
        return ok

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def timed(self, action):
        """Ejecuta un movimiento y devuelve (ok, detalle, métricas)."""
        time.sleep(0.2)
        self.peak_v, self.track, start = {}, 0.0, self.now_s()
        ok, why = action()
        duration = self.now_s() - start
        metrics = dict(duracion_s=round(duration, 2),
                       velocidad_max_rad_s=round(max(self.peak_v.values(), default=0.0), 3),
                       seguimiento_max_rad=round(self.track, 4))
        return ok, why, metrics

    def planned(self, action):
        before = self.positions()
        self.moveit.plan_only = True
        ok, why = action()
        self.moveit.plan_only = False
        moved = max(abs(a - b) for a, b in zip(self.positions(), before))
        return ok, why, moved

    def pose_errors(self, xyz):
        time.sleep(0.5)
        t = self.tf.lookup_transform('link_base', 'link_eef', Time()).transform
        reached = (t.translation.x, t.translation.y, t.translation.z)
        want, q = tool_down(*xyz).orientation, t.rotation
        dot = abs(want.x * q.x + want.y * q.y + want.z * q.z + want.w * q.w)
        data = dict(objetivo=str(tuple(xyz)), alcanzado=str(tuple(round(c, 4) for c in reached)),
                    error_mm=round(1000 * math.dist(reached, xyz), 2),
                    error_orientacion_grados=round(math.degrees(2 * math.acos(min(1.0, dot))), 2))
        if self.gazebo:   # medida independiente de TF: se pregunta a Gazebo (joint_eef es identidad)
            out = subprocess.run(['gz', 'model', '-m', 'lite6', '-l', 'link6'],
                                 capture_output=True, text=True, timeout=30).stdout
            data['error_gazebo_mm'] = round(1000 * math.dist(parse_gz_link_position(out), xyz), 2)
        return data

    def go_pose(self, test, case, xyz, linear=False):
        pose = tool_down(*xyz)
        fn = self.moveit.move_linear if linear else self.moveit.move_to_pose
        ok, why, m = self.timed(lambda: fn(pose))
        data = self.pose_errors(xyz)
        good = ok and data['error_mm'] <= POS_TOL_MM
        if self.gazebo:
            good = good and data['error_gazebo_mm'] <= POS_TOL_MM
        return self.record('ejecución simulada', test, case, good, detalle=why, **data, **m)

    def go_joints(self, test, case, target, **extra):
        ok, why, m = self.timed(lambda: self.moveit.move_to_joints(target))
        error = max(abs(a - b) for a, b in zip(self.positions(), target))
        return self.record('ejecución simulada', test, case, ok and error <= JOINT_TOL, detalle=why,
                           objetivo=str([round(v, 3) for v in target]),
                           error_articular_rad=round(error, 4), **m, **extra)

    def inverse(self, xyz, avoid=True):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.avoid_collisions = 'lite6', 'link_eef', avoid
        r.robot_state.joint_state = JointState(name=JOINTS, position=self.home)
        r.robot_state.is_diff = True
        r.pose_stamped = PoseStamped(pose=tool_down(*xyz))
        r.pose_stamped.header.frame_id = 'link_base'
        r.timeout.sec = 2
        res = self.call(self.ik, req)
        if res.error_code.val != 1:
            return None
        q = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [q[j] for j in JOINTS]

    # ------------------------------------------------------------- pruebas
    def setup(self):
        res = self.call(self.desc, GetParameters.Request(names=['robot_description']), 60.0)
        urdf = res.values[0].string_value if res.values else ''
        mode = next((m for plugin, m in MODES.items() if plugin in urdf), None)
        if mode is None:
            raise RuntimeError('El hardware cargado NO es simulado: no se envía ningún movimiento.')
        self.gazebo = mode == 'Gazebo'
        self.set_parameters([Parameter('use_sim_time', value=self.gazebo)])
        params = os.path.join(get_package_share_directory('surgical_assistant'), 'config', 'params.yaml')
        with open(params, 'r', encoding='utf-8') as f:
            self.home = yaml.safe_load(f)['task_coordinator_node']['ros__parameters']['home_joints_rad']
        self.cell = load_cell()
        return mode

    def test_start(self):
        t0, active, names = time.monotonic(), {}, []
        wanted = ('joint_state_broadcaster', 'lite6_traj_controller')
        ready = self.moveit.wait_ready(60.0)
        while time.monotonic() - t0 < 60.0:
            active = {c.name: c.state for c in self.call(self.controllers, ListControllers.Request()).controller}
            req = GetPlanningScene.Request()
            req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
            names = [o.id for o in self.call(self.scene, req).scene.world.collision_objects]
            if all(active.get(n) == 'active' for n in wanted) and 'mesa' in names \
                    and all(j in self.q for j in JOINTS):
                break
            time.sleep(1.0)
        ok = ready and all(active.get(n) == 'active' for n in wanted)
        self.record('estado', 'inicio', 'controladores y move_group', ok)
        self.record('estado', 'inicio', 'mesa en la escena', 'mesa' in names, detalle=str(names))
        q = self.positions()
        valid = self.call(self.valid, GetStateValidity.Request(group_name='lite6', robot_state=self.state(q)))
        self.record('estado', 'estado inicial', 'sin colisiones', valid.valid,
                    alcanzado=str([round(v, 3) for v in q]))
        return ok and 'mesa' in names

    @staticmethod
    def state(q):
        return RobotState(joint_state=JointState(name=JOINTS, position=[float(v) for v in q]), is_diff=True)

    def test_joint_and_cartesian(self):
        ok, why, moved = self.planned(lambda: self.moveit.move_to_joints(self.home))
        self.record('solo planificación', 'movimiento articular', 'a la espera', ok and moved < 1e-3, detalle=why)
        self.go_joints('movimiento articular', 'a la espera', self.home)
        for case, (x, y) in (('centro', (0.215, 0.0)), ('derecha', (0.22, -0.10)), ('izquierda', (0.22, 0.10))):
            self.go_pose('aproximación', case, (x, y, 0.22))
            self.go_pose('cartesiano descenso', case, (x, y, 0.12), linear=True)
            self.go_pose('cartesiano ascenso', case, (x, y, 0.22), linear=True)
        self.go_joints('retorno a la espera', 'tras cartesianos', self.home)

    def test_zones(self):
        for zone, label in (('zona_instrumental', 'zona de instrumental'), ('zona_entrega', 'zona de entrega')):
            for case, xyz in zone_targets(self.cell['zones'][zone], HEIGHTS[zone]):
                ok, why, moved = self.planned(lambda: self.moveit.move_to_pose(tool_down(*xyz)))
                self.record('solo planificación', label, case, ok and moved < 1e-3,
                            objetivo=str(xyz), detalle=why)
                self.go_pose(label, case, xyz)
                self.go_joints('retorno a la espera', f'desde {label} {case}', self.home)

    def test_collisions(self):
        for case, xyz in (('bajo zona de instrumental', (0.28, 0.0, -0.01)),
                          ('bajo zona de entrega', (0.12, 0.30, -0.01)),
                          ('bajo el lado derecho', (0.22, -0.15, -0.01))):
            target = self.inverse(xyz, avoid=False)
            if target is None:
                self.record('colisión', 'detección', case, False, detalle='sin solución cinemática')
                continue
            val = self.call(self.valid, GetStateValidity.Request(group_name='lite6', robot_state=self.state(target)))
            pairs = sorted({f'{c.contact_body_1}-{c.contact_body_2}' for c in val.contacts})
            self.record('colisión', 'detección', case, not val.valid and any('mesa' in p for p in pairs),
                        objetivo=str(xyz), detalle=';'.join(pairs))
            ok, why, moved = self.planned(lambda: self.moveit.move_to_joints(target))
            self.record('colisión', 'rechazo del plan', case, not ok and moved < 1e-3, detalle=why)
        self.go_pose('aproximación', 'sobre la mesa', (0.28, 0.0, 0.12))
        before = self.positions()
        ok, why = self.moveit.move_linear(tool_down(0.28, 0.0, -0.03))
        moved = max(abs(a - b) for a, b in zip(self.positions(), before))
        self.record('colisión', 'rechazo cartesiano', 'línea recta hacia la mesa', not ok and moved < 1e-3,
                    detalle=why)
        self.go_joints('retorno a la espera', 'tras colisiones', self.home)

    def test_speeds(self):
        """Movimiento de todo el brazo entre las dos zonas a distintas escalas de MoveIt."""
        a = self.inverse((0.30, -0.12, HEIGHTS['zona_instrumental']))
        b = self.inverse((0.10, 0.30, HEIGHTS['zona_entrega']))
        if a is None or b is None:
            self.record('ejecución simulada', 'velocidad', 'cinemática', False, detalle='sin solución')
            return
        try:
            for scale in SCALES:
                self.moveit.vel = self.moveit.acc = 0.2
                self.go_joints('velocidad', 'ir al punto de partida', a, escala=0.2)
                self.moveit.vel = self.moveit.acc = scale
                self.go_joints('velocidad', f'instrumental → entrega al {scale:.0%}', b, escala=scale)
                self.go_joints('velocidad', f'entrega → instrumental al {scale:.0%}', a, escala=scale)
            # Sin mover la muñeca, para que su límite no frene a las demás articulaciones.
            for joint, delta in ((1, 1.5), (2, 0.5), (3, 0.8), (5, -1.0)):
                target = list(self.home)
                target[joint - 1] += delta
                self.moveit.vel = self.moveit.acc = 1.0
                self.go_joints('velocidad por articulación', f'J{joint} {delta:+.1f} rad al 100%', target, escala=1.0)
                self.go_joints('velocidad por articulación', f'J{joint} vuelta al 100%', self.home, escala=1.0)
        finally:
            self.moveit.vel = self.moveit.acc = 0.2
        self.go_joints('retorno a la espera', 'tras velocidades', self.home)

    def run_all(self, repeat):
        mode = self.setup()
        print(f'Modalidad: {mode}', flush=True)
        if not self.test_start():
            return mode
        for self.rep in range(1, repeat + 1):
            self.test_joint_and_cartesian()
            self.test_zones()
            self.test_collisions()
            self.test_speeds()
        return mode

    def save(self, folder, mode):
        os.makedirs(folder, exist_ok=True)
        base = os.path.join(folder, f"{datetime.now():%Y%m%d_%H%M%S}_{mode.split()[0].lower()}")
        with open(base + '.csv', 'w', encoding='utf-8', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(self.rows)
        passed = sum(r['correcta'] for r in self.rows)
        with open(base + '.md', 'w', encoding='utf-8') as f:
            f.write(f'# Pruebas de la celda: {mode}\n\nFecha: {datetime.now():%Y-%m-%d %H:%M}. '
                    f'Comprobaciones correctas: {passed}/{len(self.rows)}.\n\n'
                    'Resultados de simulación: no describen el robot físico.\n\n' + summarize(self.rows))
        print(f'Resultado: {passed}/{len(self.rows)} comprobaciones correctas\nRegistro: {base}.csv y .md')


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Pruebas repetibles de la celda simulada.')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--output', default='resultados')
    opts = parser.parse_args(remove_ros_args(args or sys.argv)[1:])
    rclpy.init(args=args)
    node = CellTests()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    ok, mode = False, 'desconocida'
    try:
        mode = node.run_all(opts.repeat)
        ok = bool(node.rows) and all(r['correcta'] for r in node.rows)
    except Exception as exc:  # noqa: BLE001
        print(f'[ERROR] {exc!r}')
    finally:
        if node.rows:
            node.save(opts.output, mode)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
