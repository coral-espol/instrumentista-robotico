"""Pruebas 3 y 4 del gripper: abrir y cerrar, con la simulación en marcha.

    ros2 run surgical_cell_sim verify_gripper_control [--config gripper.yaml]

Requiere `lite6_cell_gazebo.launch.py gripper:=true` con `gripper.control` definido, incluidas
`open_position` y `close_position`. Comprueba que la articulación actuada llega a cada posición
y que las articulaciones `mimic` la siguen según su multiplicador. No usa objetos.
"""
import argparse
import sys

import rclpy

from surgical_cell_sim.gripper import control_enabled, load_gripper
from surgical_cell_sim.gripper_check import Description, expanded_urdf, mimic_relations
from surgical_cell_sim.gripper_command import GripperCommander


def open_close_steps(node, cfg, relations, duration):
    """Abre, cierra y abre de nuevo; produce (nombre, ok, detalle) de cada comprobación."""
    control = cfg['control']
    for label, key in (('3. abrir', 'open_position'), ('4. cerrar', 'close_position'),
                       ('3b. abrir de nuevo', 'open_position')):
        target = control[key]
        result = node.move(target, duration)
        position = result['position']
        yield (label, result['reached'],
               f"posición {position if position is None else round(position, 4)} (objetivo {target}, "
               f"tolerancia {control['tolerance']})")
        for joint, (reference, multiplier, offset) in relations.items():
            if reference != control['joint']:
                yield (f'   {joint} sigue a {reference}', False, 'referencia distinta de control.joint')
                continue
            value, expected = node.position(joint), multiplier * node.position() + offset
            ok = value is not None and abs(value - expected) <= float(control['tolerance'])
            yield (f'   {joint} sigue a {reference}', ok,
                   f"{value if value is None else round(value, 4)} (previsto {expected:.4f})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='')
    parser.add_argument('--duration', type=float, default=2.0)
    args = parser.parse_args()
    cfg = load_gripper(args.config)
    control = cfg['control']
    if not control_enabled(cfg) or control['open_position'] is None or control['close_position'] is None:
        print('Falta definir gripper.control (joint, open_position, close_position)')
        return 1
    relations = mimic_relations(Description(expanded_urdf(cfg)), control['mimic_joints'])

    rclpy.init()
    node = GripperCommander(cfg)
    failures = 0

    def report(name, ok, detail=''):
        nonlocal failures
        failures += not ok
        print(f"[{'PASA ' if ok else 'FALLA'}] {name}  {detail}")

    try:
        if not node.ready():
            print('No hay servidor de acción o estado del gripper: ¿está la simulación con gripper:=true?')
            return 1
        report('estado de la articulación actuada', True, f"{control['joint']} = {node.position():.4f}")
        for name, ok, detail in open_close_steps(node, cfg, relations, args.duration):
            report(name, ok, detail)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(f'Resultado: {failures} fallas' if failures else 'Resultado: sin fallas')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
