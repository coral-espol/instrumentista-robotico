"""Comprueba el gripper del equipo acoplado al Lite 6 antes de usarlo en simulación.

    ros2 run surgical_cell_sim verify_gripper [--config config/gripper.yaml]

Expande el Xacro envolvente (robot oficial + gripper) y revisa el URDF resultante. No arranca
Gazebo ni MoveIt. Código de salida 1 si alguna comprobación es FALLA.
"""
import argparse
import os
import sys
import tempfile

from surgical_cell_sim.gripper import build_wrapper_xacro, load_gripper
from surgical_cell_sim.gripper_check import FAIL, URDF_MAPPINGS, check_description, expand

VENDOR = '$(find xarm_description)/urdf/xarm_device.urdf.xacro'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='', help='gripper.yaml (por defecto el instalado)')
    args = parser.parse_args()
    try:
        cfg = load_gripper(args.config)
    except ValueError as error:
        print(f'No se puede comprobar: {error}')
        return 1
    with tempfile.TemporaryDirectory(prefix='gripper_') as tmp:
        paths = {}
        for name, text in (('con_gripper', build_wrapper_xacro(cfg)),
                           ('oficial', f'<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="r">'
                                       f'<xacro:include filename="{VENDOR}"/></robot>')):
            paths[name] = os.path.join(tmp, f'{name}.urdf.xacro')
            with open(paths[name], 'w', encoding='utf-8') as f:
                f.write(text)
        try:
            final = expand(paths['con_gripper'], URDF_MAPPINGS)
            vendor = expand(paths['oficial'], URDF_MAPPINGS)
        except Exception as error:      # xacro informa errores de varios tipos
            print(f'FALLA: no se pudo expandir el Xacro ({type(error).__name__}: {error})')
            return 1
    results = check_description(final, vendor, cfg)
    for status, name, detail in results:
        print(f'[{status:<11}] {name}' + (f'  {detail}' if detail else ''))
    failed = sum(status == FAIL for status, _, _ in results)
    print(f'Resultado: {failed} fallas' if failed else 'Resultado: sin fallas')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
