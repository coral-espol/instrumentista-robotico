#!/usr/bin/env python3
"""Verificación de movimientos con MoveIt 2, con fake hardware o en Gazebo. Nunca con el robot real.

Comprueba articulaciones, mesa, planificación sin ejecutar, ejecución articular, objetivos
cartesianos, rechazo de una postura que invade la mesa y regreso a la espera.
En Gazebo añade una prueba de las muñecas a la velocidad máxima que permite MoveIt.
Se niega a mover nada si el hardware cargado no es uno de esos dos simulados.
"""
from __future__ import annotations

import math
import os
import sys
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, GetPositionIK, GetStateValidity
from rcl_interfaces.srv import GetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

from surgical_assistant.geometry import quat_from_rpy
from surgical_assistant.robot_clients import MoveItClient

JOINTS = [f'joint{i}' for i in range(1, 7)]
MODES = {'uf_robot_hardware/UFRobotFakeSystemHardware': 'fake hardware',
         'gz_ros2_control/GazeboSimSystem': 'Gazebo'}


class PlanOnlyClient(MoveItClient):
    plan_only = False

    def _plan_options(self):
        opt = super()._plan_options()
        opt.plan_only = self.plan_only
        return opt


def tool_down(x, y, z) -> Pose:
    p = Pose()
    p.position.x, p.position.y, p.position.z = x, y, z
    (p.orientation.x, p.orientation.y,
     p.orientation.z, p.orientation.w) = quat_from_rpy(math.pi, 0.0, 0.0)
    return p


class Verifier(Node):
    def __init__(self):
        super().__init__('verify_motion')
        cb = ReentrantCallbackGroup()
        self.q, self.peak_v = {}, {}
        self.create_subscription(JointState, '/joint_states', self.on_joints, 100, callback_group=cb)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.moveit = PlanOnlyClient(self, cb, 'lite6', 'link_eef', 'link_base', JOINTS)
        self.scene = self.create_client(GetPlanningScene, 'get_planning_scene', callback_group=cb)
        self.ik = self.create_client(GetPositionIK, 'compute_ik', callback_group=cb)
        self.valid = self.create_client(GetStateValidity, 'check_state_validity', callback_group=cb)
        self.desc = self.create_client(GetParameters, 'robot_state_publisher/get_parameters', callback_group=cb)
        self.results = []

    def on_joints(self, msg):
        self.q.update(zip(msg.name, msg.position))
        for name, v in zip(msg.name, msg.velocity):
            self.peak_v[name] = max(self.peak_v.get(name, 0.0), abs(v))

    def call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'servicio {client.srv_name} no disponible')
        future = client.call_async(request)
        t0 = time.monotonic()
        while not future.done():
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(f'sin respuesta de {client.srv_name}')
            time.sleep(0.02)
        return future.result()

    def report(self, name, ok, detail=''):
        self.results.append(ok)
        print(f'[{"PASA " if ok else "FALLA"}] {name}  {detail}', flush=True)
        return ok

    def positions(self):
        time.sleep(0.5)
        return [self.q.get(j, float('nan')) for j in JOINTS]

    def eef(self):
        time.sleep(0.5)
        t = self.tf.lookup_transform('link_base', 'link_eef', Time()).transform.translation
        return (t.x, t.y, t.z)

    def check_joints(self, name, result, target):
        ok, why = result
        error = max(abs(a - b) for a, b in zip(self.positions(), target))
        return self.report(name, ok and error < 0.02, why or f'error máx {error:.4f} rad')

    def check_pose(self, name, result, xyz):
        ok, why = result
        pos = self.eef()
        error = math.dist(pos, xyz)
        return self.report(name, ok and error < 0.005,
                           why or f'link_eef={tuple(round(c, 3) for c in pos)} error {error * 1000:.1f} mm')

    def run(self) -> None:
        # Salvaguarda: no continuar si no es un hardware simulado conocido.
        res = self.call(self.desc, GetParameters.Request(names=['robot_description']), 30.0)
        urdf = res.values[0].string_value if res.values else ''
        mode = next((m for plugin, m in MODES.items() if plugin in urdf), None)
        if mode is None:
            raise RuntimeError('El hardware cargado NO es simulado: no se envía ningún movimiento.')
        gazebo = mode == 'Gazebo'
        self.set_parameters([Parameter('use_sim_time', value=gazebo)])
        print(f'Modalidad: {mode}', flush=True)
        if not self.moveit.wait_ready(30.0):
            raise RuntimeError('move_group no disponible')
        params = os.path.join(get_package_share_directory('surgical_assistant'), 'config', 'params.yaml')
        with open(params, 'r', encoding='utf-8') as f:
            home = yaml.safe_load(f)['task_coordinator_node']['ros__parameters']['home_joints_rad']

        t0 = time.monotonic()
        while not all(j in self.q for j in JOINTS) and time.monotonic() - t0 < 15.0:
            time.sleep(0.1)
        self.report('1. seis articulaciones en /joint_states', all(j in self.q for j in JOINTS))

        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        names, t0 = [], time.monotonic()
        while 'mesa' not in names and time.monotonic() - t0 < 30.0:
            names = [o.id for o in self.call(self.scene, req).scene.world.collision_objects]
            time.sleep(0.5)
        if not self.report('2. mesa en la escena de planificación', 'mesa' in names, str(names)):
            return

        before = self.positions()
        self.moveit.plan_only = True
        ok, why = self.moveit.move_to_joints(home)
        moved = max(abs(a - b) for a, b in zip(self.positions(), before))
        self.report('3. planificación articular SIN ejecutar', ok and moved < 1e-3, why or f'movimiento {moved:.4f} rad')
        self.moveit.plan_only = False

        self.check_joints(f'4. ejecución articular a la espera ({mode})', self.moveit.move_to_joints(home), home)
        for name, xyz, fn in (
                ('5. descenso cartesiano en línea recta', (0.20, 0.0, 0.15), self.moveit.move_linear),
                ('6. ascenso cartesiano en línea recta', (0.20, 0.0, 0.25), self.moveit.move_linear),
                ('7. objetivo en la zona de instrumental', (0.28, -0.12, 0.18), self.moveit.move_to_pose),
                ('8. objetivo de entrega a la izquierda', (0.10, 0.30, 0.30), self.moveit.move_to_pose)):
            self.check_pose(name, fn(tool_down(*xyz)), xyz)

        # Postura que invade la mesa: debe detectarse como colisión y no planificarse.
        ik = GetPositionIK.Request()
        ik.ik_request.group_name = 'lite6'
        ik.ik_request.ik_link_name = 'link_eef'
        ik.ik_request.avoid_collisions = False
        ik.ik_request.robot_state.is_diff = True
        ik.ik_request.pose_stamped = PoseStamped(pose=tool_down(0.28, 0.0, -0.01))
        ik.ik_request.pose_stamped.header.frame_id = 'link_base'
        ik.ik_request.timeout.sec = 2
        sol = self.call(self.ik, ik)
        if self.report('9a. cinemática de la postura bajo la mesa', sol.error_code.val == 1, f'código {sol.error_code.val}'):
            q = dict(zip(sol.solution.joint_state.name, sol.solution.joint_state.position))
            target = [q[j] for j in JOINTS]
            sv = GetStateValidity.Request(group_name='lite6')
            sv.robot_state.joint_state = JointState(name=JOINTS, position=target)
            sv.robot_state.is_diff = True
            val = self.call(self.valid, sv)
            pairs = sorted({f'{c.contact_body_1}-{c.contact_body_2}' for c in val.contacts})
            self.report('9b. colisión con la mesa detectada', not val.valid and any('mesa' in p for p in pairs), str(pairs))
            before = self.positions()
            self.moveit.plan_only = True
            ok, why = self.moveit.move_to_joints(target)
            self.moveit.plan_only = False
            moved = max(abs(a - b) for a, b in zip(self.positions(), before))
            self.report('9c. MoveIt rechaza planificar hacia ella', not ok and moved < 1e-3, why)

        self.check_joints('10. regreso a la configuración de espera', self.moveit.move_to_joints(home), home)

        if gazebo:
            self.check_wrist(home)

    def check_wrist(self, home):
        """Giros amplios de J4 y J6 con el 100 % de velocidad y aceleración que permite MoveIt."""
        self.moveit.vel = self.moveit.acc = 1.0
        for n, (joint, delta) in enumerate(((4, 1.5), (4, -1.5), (6, 2.5), (6, -2.5)), 1):
            target = list(home)
            target[joint - 1] += delta
            for label, goal in (('ida', target), ('vuelta', home)):
                self.peak_v = {}
                result = self.moveit.move_to_joints(goal)
                peak = self.peak_v.get(f'joint{joint}', float('nan'))
                ok, why = result
                error = max(abs(a - b) for a, b in zip(self.positions(), goal))
                self.report(f'11.{n} J{joint} {delta:+.1f} rad {label} al 100 %',
                            ok and error < 0.02 and peak <= 1.1,
                            f'{why} error máx {error:.4f} rad, velocidad máx medida {peak:.2f} rad/s')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Verifier()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    ok = False
    try:
        node.run()
        ok = bool(node.results) and all(node.results)
        print(f'Resultado: {sum(node.results)}/{len(node.results)} comprobaciones correctas')
    except Exception as exc:  # noqa: BLE001
        print(f'[ERROR] {exc}')
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
