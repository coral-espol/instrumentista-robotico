"""Abre y cierra el gripper a través de MoveIt (grupo `gripper`), con la simulación en marcha.

    ros2 run surgical_cell_sim verify_gripper_moveit [--config gripper.yaml]

Comprueba la vía que usará el coordinador si mueve el gripper con MoveIt: planificar y ejecutar
hacia la posición abierta y cerrada, y que las articulaciones `mimic` la sigan.
"""
import argparse
import os
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from surgical_assistant.robot_clients import MoveItClient

from surgical_cell_sim.gripper import GRIPPER_GROUP, build_wrapper_xacro, control_enabled, load_gripper
from surgical_cell_sim.gripper_check import Description, URDF_MAPPINGS, expand, mimic_relations


class Verifier(Node):
    def __init__(self, cfg):
        super().__init__('verify_gripper_moveit')
        self.control = cfg['control']
        cb = ReentrantCallbackGroup()
        self.q = {}
        self.create_subscription(JointState, '/joint_states', self._on_state, 20, callback_group=cb)
        self.moveit = MoveItClient(self, cb, GRIPPER_GROUP, 'link_eef', 'link_base', [self.control['joint']])
        self.failures = 0

    def _on_state(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def report(self, name, ok, detail=''):
        self.failures += not ok
        print(f"[{'PASA ' if ok else 'FALLA'}] {name}  {detail}", flush=True)

    def run(self, relations):
        joint, tol = self.control['joint'], float(self.control['tolerance'])
        if not self.moveit.wait_ready(30.0):
            raise RuntimeError('move_group no disponible')
        deadline = time.monotonic() + 15
        while joint not in self.q and time.monotonic() < deadline:
            time.sleep(0.1)
        for label, key in (('3m. abrir con MoveIt', 'open_position'), ('4m. cerrar con MoveIt', 'close_position'),
                           ('3n. abrir de nuevo con MoveIt', 'open_position')):
            target = self.control[key]
            # MoveIt elige cualquier destino dentro de su tolerancia: se le pide más estrecha que la
            # usada para juzgar el resultado.
            ok, why = self.moveit.move_to_joints([target], tol=tol / 4)
            time.sleep(0.5)
            position = self.q.get(joint)
            reached = position is not None and abs(position - target) <= tol
            self.report(label, ok and reached, why or f'posición {position:.4f} (objetivo {target})')
            for mimic, (reference, multiplier, offset) in relations.items():
                expected = multiplier * position + offset if position is not None else None
                value = self.q.get(mimic)
                self.report(f'   {mimic} sigue a {reference}', reference == joint and value is not None
                            and abs(value - expected) <= tol, f'{value} (previsto {expected})')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='')
    args = parser.parse_args()
    cfg = load_gripper(args.config)
    control = cfg['control']
    if not control_enabled(cfg) or control['open_position'] is None or control['close_position'] is None:
        print('Falta definir gripper.control (joint, open_position, close_position)')
        return 1
    with tempfile.TemporaryDirectory(prefix='gripper_') as tmp:
        path = os.path.join(tmp, 'g.urdf.xacro')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(build_wrapper_xacro(cfg))
        relations = mimic_relations(Description(expand(path, URDF_MAPPINGS)), control['mimic_joints'])
    rclpy.init()
    node = Verifier(cfg)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.run(relations)
    except Exception as error:  # noqa: BLE001
        print(f'[ERROR] {error}')
        node.failures += 1
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    print(f'Resultado: {node.failures} fallas' if node.failures else 'Resultado: sin fallas')
    return 1 if node.failures else 0


if __name__ == '__main__':
    sys.exit(main())
