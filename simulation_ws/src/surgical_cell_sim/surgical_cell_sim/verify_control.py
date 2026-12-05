#!/usr/bin/env python3
"""Verificación de ros2_control en Gazebo, sin MoveIt. SOLO para la simulación.

Comprueba controladores, interfaces, /joint_states y el seguimiento de trayectorias de cada
articulación. Se niega a mover nada si el hardware cargado no es el de Gazebo.

    ros2 run surgical_cell_sim verify_control      (con lite6_cell_gazebo.launch.py en marcha)
"""
from __future__ import annotations

import os
import sys
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f'joint{i}' for i in range(1, 7)]
GAZEBO_PLUGIN = 'gz_ros2_control/GazeboSimSystem'
CONTROLLER = 'lite6_traj_controller'
GOAL_TOL = 0.01     # rad, la tolerancia final del fabricante
# (articulación, desplazamiento desde la espera [rad], velocidad máxima pedida [rad/s])
MOVES = [(1, 0.8, 0.5), (2, 0.3, 0.5), (3, 0.3, 0.5), (4, 1.0, 0.5), (5, 0.6, 0.5), (6, 1.0, 0.5),
         (1, 0.8, 1.5), (4, 1.0, 1.0), (4, 1.0, 2.0), (5, 0.6, 1.5), (6, 1.0, 1.0), (6, 1.0, 2.0)]


class Verifier(Node):
    def __init__(self):
        super().__init__('verify_control', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cb = ReentrantCallbackGroup()
        self.q, self.stamps = {}, []
        self.peak_v = [0.0] * 6
        self.peak_e = [0.0] * 6
        self.create_subscription(JointState, '/joint_states', self.on_joints, 100, callback_group=cb)
        self.create_subscription(JointTrajectoryControllerState, f'/{CONTROLLER}/controller_state',
                                 self.on_state, 50, callback_group=cb)
        self.desc = self.create_client(GetParameters, 'robot_state_publisher/get_parameters', callback_group=cb)
        self.ctrl = self.create_client(ListControllers, 'controller_manager/list_controllers', callback_group=cb)
        self.hw = self.create_client(ListHardwareInterfaces, 'controller_manager/list_hardware_interfaces',
                                     callback_group=cb)
        self.action = ActionClient(self, FollowJointTrajectory, f'{CONTROLLER}/follow_joint_trajectory',
                                   callback_group=cb)
        self.results = []

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity))
        self.q.update(pos)
        self.stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        for i, j in enumerate(JOINTS):
            self.peak_v[i] = max(self.peak_v[i], abs(vel.get(j, 0.0)))

    def on_state(self, msg):
        error = dict(zip(msg.joint_names, msg.error.positions))
        for i, j in enumerate(JOINTS):
            self.peak_e[i] = max(self.peak_e[i], abs(error.get(j, 0.0)))

    def wait(self, future, timeout, what):
        t0 = time.monotonic()
        while not future.done():
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(f'sin respuesta de {what}')
            time.sleep(0.02)
        return future.result()

    def call(self, client, request, timeout=30.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'servicio {client.srv_name} no disponible')
        return self.wait(client.call_async(request), timeout, client.srv_name)

    def report(self, name, ok, detail=''):
        self.results.append(ok)
        print(f'[{"PASA " if ok else "FALLA"}] {name}  {detail}', flush=True)
        return ok

    def positions(self):
        time.sleep(0.5)
        return [self.q.get(j, float('nan')) for j in JOINTS]

    def move(self, target, duration):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        point = JointTrajectoryPoint(positions=[float(v) for v in target], velocities=[0.0] * 6)
        point.time_from_start.sec = int(duration)
        point.time_from_start.nanosec = int((duration % 1.0) * 1e9)
        goal.trajectory.points = [point]
        self.peak_v, self.peak_e = [0.0] * 6, [0.0] * 6
        handle = self.wait(self.action.send_goal_async(goal), 15.0, 'envío de trayectoria')
        if not handle.accepted:
            return False, 'objetivo rechazado', float('nan')
        result = self.wait(handle.get_result_async(), 60.0, 'resultado de trayectoria').result
        error = max(abs(a - b) for a, b in zip(self.positions(), target))
        return result.error_code == result.SUCCESSFUL, f'código {result.error_code} {result.error_string}', error

    def check_move(self, name, target, duration, joint=None, speed=None):
        ok, why, error = self.move(target, duration)
        i = joint - 1 if joint else max(range(6), key=lambda k: self.peak_e[k])
        detail = (f'error final {error:.4f} rad, seguimiento máx {self.peak_e[i]:.4f} rad (J{i + 1}), '
                  f'velocidad medida {self.peak_v[i]:.2f} rad/s')
        # Una velocidad muy superior a la pedida indica una simulación inestable.
        stable = speed is None or self.peak_v[i] <= 1.5 * speed
        self.report(name, ok and stable and error <= GOAL_TOL, detail if ok else f'{why} | {detail}')

    def run(self):
        res = self.call(self.desc, GetParameters.Request(names=['robot_description']), 60.0)
        urdf = res.values[0].string_value if res.values else ''
        if GAZEBO_PLUGIN not in urdf:
            raise RuntimeError('El hardware cargado NO es el de Gazebo: no se envía ningún movimiento.')

        active, t0 = {}, time.monotonic()
        wanted = {'joint_state_broadcaster', CONTROLLER}
        while time.monotonic() - t0 < 60.0:
            active = {c.name: c.state for c in self.call(self.ctrl, ListControllers.Request()).controller}
            if all(active.get(n) == 'active' for n in wanted):
                break
            time.sleep(1.0)
        if not self.report('1. controladores activos', all(active.get(n) == 'active' for n in wanted), str(active)):
            return

        hw = self.call(self.hw, ListHardwareInterfaces.Request())
        claimed = {i.name for i in hw.command_interfaces if i.is_claimed}
        states = {i.name for i in hw.state_interfaces if i.is_available}
        need = {f'{j}/{k}' for j in JOINTS for k in ('position', 'velocity')}
        self.report('2. interfaces de comando reclamadas', claimed == need, f'{len(claimed)}/{len(need)}')
        self.report('3. interfaces de estado disponibles', need <= states, f'{len(need & states)}/{len(need)}')

        self.stamps = []
        start = self.positions()
        time.sleep(5.0)
        rate = (len(self.stamps) - 1) / (self.stamps[-1] - self.stamps[0]) if len(self.stamps) > 1 else 0.0
        self.report('4. seis articulaciones en /joint_states', all(j in self.q for j in JOINTS) and rate > 0,
                    f'{rate:.0f} mensajes por segundo simulado')
        drift = max(abs(a - b) for a, b in zip(self.positions(), start))
        self.report('5. el brazo se sostiene con gravedad', drift < 0.005, f'deriva máx {drift:.5f} rad')

        if not self.action.wait_for_server(timeout_sec=20.0):
            raise RuntimeError('acción de trayectoria no disponible')
        params = os.path.join(get_package_share_directory('surgical_assistant'), 'config', 'params.yaml')
        with open(params, 'r', encoding='utf-8') as f:
            home = yaml.safe_load(f)['task_coordinator_node']['ros__parameters']['home_joints_rad']

        self.check_move('6. ir a la espera', home, 4.0)
        for n, (joint, delta, speed) in enumerate(MOVES, 1):
            target = list(home)
            target[joint - 1] += delta
            duration = 1.5 * abs(delta) / speed       # perfil cúbico: pico = 1,5·Δ/T
            # Cada ensayo debe partir de la espera, aunque el anterior haya fallado.
            if max(abs(a - b) for a, b in zip(self.positions(), home)) > GOAL_TOL:
                self.check_move(f'7.{n:02d}  recuperación lenta a la espera', home, 6.0)
            self.check_move(f'7.{n:02d}a J{joint} ida    a {speed} rad/s', target, duration, joint, speed)
            if max(abs(a - b) for a, b in zip(self.positions(), target)) <= GOAL_TOL:
                self.check_move(f'7.{n:02d}b J{joint} vuelta a {speed} rad/s', home, duration, joint, speed)
        self.check_move('8. regreso a la espera', home, 2.0)


def main(args=None):
    rclpy.init(args=args)
    node = Verifier()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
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
