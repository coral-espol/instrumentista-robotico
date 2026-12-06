"""Abre o cierra el gripper en simulación y informa de dónde quedó la articulación.

    ros2 run surgical_cell_sim gripper_command open|close [--config gripper.yaml]
    ros2 run surgical_cell_sim gripper_command --position 0.004

Usa el controlador definido en `gripper.control` (trajectory o parallel_gripper). Código de salida:
0 si llegó a la posición pedida, 2 si se detuvo antes (p. ej. al cerrar sobre un objeto), 1 si
hubo un error.
"""
import argparse
import sys
import time
from typing import Dict, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

from surgical_cell_sim.gripper import action_name, control_enabled, load_gripper


class GripperCommander(Node):
    def __init__(self, cfg: Dict):
        super().__init__('gripper_command')
        self.cfg, self.control = cfg, cfg['control']
        self.positions: Dict[str, float] = {}
        self.create_subscription(JointState, '/joint_states', self._on_state, 10)
        if self.control['type'] == 'trajectory':
            from control_msgs.action import FollowJointTrajectory as Action
        else:
            from control_msgs.action import ParallelGripperCommand as Action
        self.action = Action
        self.client = ActionClient(self, Action, action_name(cfg))

    def _on_state(self, msg: JointState):
        self.positions.update(zip(msg.name, msg.position))

    def spin_until(self, condition, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if condition():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return condition()

    def position(self, joint: Optional[str] = None) -> Optional[float]:
        return self.positions.get(joint or self.control['joint'])

    def ready(self, timeout: float = 15.0) -> bool:
        return (self.spin_until(lambda: self.client.server_is_ready(), timeout)
                and self.spin_until(lambda: self.position() is not None, timeout))

    def goal(self, target: float, duration: float):
        joint = self.control['joint']
        goal = self.action.Goal()
        if self.control['type'] == 'trajectory':
            from builtin_interfaces.msg import Duration
            from trajectory_msgs.msg import JointTrajectoryPoint
            goal.trajectory.joint_names = [joint]
            point = JointTrajectoryPoint(positions=[float(target)])
            point.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1) * 1e9))
            goal.trajectory.points = [point]
        else:
            goal.command.name = [joint]
            goal.command.position = [float(target)]
        return goal

    def move(self, target: float, duration: float = 2.0, timeout: float = 20.0) -> Dict:
        """Envía la orden y espera el resultado. `reached`: la articulación quedó en el objetivo."""
        handle_future = self.client.send_goal_async(self.goal(target, duration))
        if not self.spin_until(handle_future.done, 5.0):
            return {'accepted': False, 'reached': False, 'position': self.position(), 'status': 'sin respuesta'}
        handle = handle_future.result()
        if not handle.accepted:
            return {'accepted': False, 'reached': False, 'position': self.position(), 'status': 'rechazada'}
        result_future = handle.get_result_async()
        finished = self.spin_until(result_future.done, timeout)
        self.spin_until(lambda: False, 0.5)         # deja llegar el último estado
        position = self.position()
        status = result_future.result().status if finished else None
        return {'accepted': True, 'status': status if finished else 'sin resultado',
                'reached': position is not None and abs(position - target) <= float(self.control['tolerance']),
                'position': position}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', nargs='?', choices=('open', 'close'))
    parser.add_argument('--position', type=float)
    parser.add_argument('--config', default='')
    parser.add_argument('--duration', type=float, default=2.0)
    args = parser.parse_args()
    if (args.action is None) == (args.position is None):
        parser.error('indique open, close o --position')
    try:
        cfg = load_gripper(args.config)
    except ValueError as error:
        print(f'No se puede ordenar: {error}')
        return 1
    if not control_enabled(cfg):
        print('gripper.control.joint sin definir: no hay articulación que comandar')
        return 1
    control = cfg['control']
    target = args.position
    if args.action:
        target = control[f'{args.action}_position' if args.action == 'open' else 'close_position']
        if target is None:
            print(f'gripper.control.{args.action}_position sin definir')
            return 1

    rclpy.init()
    node = GripperCommander(cfg)
    try:
        if not node.ready():
            print(f'No hay servidor de acción {action_name(cfg)} o estado de {control["joint"]}: '
                  '¿está la simulación con gripper:=true?')
            return 1
        result = node.move(target, args.duration)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    position = result['position']
    shown = 'sin dato' if position is None else f'{position:.4f}'
    if not result['accepted']:
        print(f"Orden {result['status']}")
        return 1
    print(f"{control['joint']}: {shown} (objetivo {target:.4f}, tolerancia {control['tolerance']})")
    if result['reached']:
        print('Alcanzó la posición pedida')
        return 0
    print('Se detuvo antes de la posición pedida')
    return 2


if __name__ == '__main__':
    sys.exit(main())
