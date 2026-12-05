"""Comprueba en Gazebo que el objeto de prueba reposa estable sobre la mesa.

    ros2 run surgical_cell_sim verify_object [--samples 10] [--interval 1.0] [--object-file F]

Requiere lite6_cell_gazebo.launch.py object:=true. Usa la pose que informa Gazebo.
Si se lanzó con object_file, pasar el mismo archivo.
"""
import argparse
import math
import subprocess
import sys
import time

from surgical_cell_sim.cell import load_cell
from surgical_cell_sim.grasp_object import (evaluate_rest, load_object, parse_gz_model_pose,
                                            rest_pose)


def read_pose(name):
    out = subprocess.run(['gz', 'model', '-m', name, '-p'],
                         capture_output=True, text=True, timeout=20).stdout
    return parse_gz_model_pose(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=int, default=10)
    parser.add_argument('--interval', type=float, default=1.0)
    parser.add_argument('--object-file', default='')
    args = parser.parse_args()

    obj = load_object(args.object_file)
    expected = rest_pose(obj, load_cell())
    samples = []
    try:
        for i in range(args.samples):
            if i:
                time.sleep(args.interval)
            samples.append(read_pose(obj['name']))
        result = evaluate_rest(samples, expected)
    except (ValueError, subprocess.TimeoutExpired) as error:
        print(f'FALLA: no se pudo evaluar el objeto ({error})')
        return 1

    xyz, rpy = samples[-1]
    print(f"Objeto {obj['name']}: {len(samples)} muestras cada {args.interval} s")
    print(f"  pose prevista (x y z): {' '.join(f'{v:.4f}' for v in expected[:3])}")
    print(f"  última pose   (x y z): {' '.join(f'{v:.4f}' for v in xyz)}"
          f'   yaw {math.degrees(rpy[2]):.2f}°')
    print(f"  error de posición máx: {1000 * result['error_posicion_m']:.3f} mm")
    print(f"  deriva máx:            {1000 * result['deriva_m']:.3f} mm")
    print(f"  inclinación máx:       {math.degrees(result['inclinacion_rad']):.3f}°")
    print('CORRECTA: reposo estable' if result['estable'] else 'FALLA: reposo no estable')
    return 0 if result['estable'] else 1


if __name__ == '__main__':
    sys.exit(main())
