"""Mide en Gazebo la fricción efectiva del objeto de prueba sobre planos inclinados.

    ros2 run surgical_cell_sim verify_friction [--engine bullet|dart|ambos] [--output DIR]

Arranca su propio servidor de Gazebo sin ventana, avanza la simulación por pasos y lo cierra.
No usar con otra simulación abierta.
"""
import argparse
import datetime
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

from surgical_cell_sim.friction import (WORLD_NAME, build_incline_world, cases, measure,
                                        parse_pose_info, report, rule_fit)
from surgical_cell_sim.gazebo import GZ_VERSION, gz_executable
from surgical_cell_sim.grasp_object import load_object
from surgical_cell_sim.guard import ensure_no_controller_running
from surgical_cell_sim.world import STEP_S

ENGINES = {'bullet': 'gz-physics-bullet-featherstone-plugin', 'dart': 'gz-physics-dartsim-plugin'}
SETTLE_S = 0.2      # tiempo simulado antes de la primera muestra
DT_S = 0.2          # separación entre muestras


def gz(*args, timeout=30):
    return subprocess.run(['gz', *args], capture_output=True, text=True, timeout=timeout).stdout


def iterations():
    out = gz('topic', '-e', '-t', f'/world/{WORLD_NAME}/stats', '-n', '1')
    found = re.search(r'^iterations: (\d+)', out, re.MULTILINE)
    return int(found.group(1)) if found else 0


def advance(seconds, total):
    """Avanza la simulación en pausa y espera a llegar a `total` iteraciones."""
    steps = round(seconds / STEP_S)
    gz('service', '-s', f'/world/{WORLD_NAME}/control', '--reqtype', 'gz.msgs.WorldControl',
       '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req',
       f'pause: true, multi_step: {steps}')
    total += steps
    deadline = time.monotonic() + 60
    while iterations() < total:
        if time.monotonic() > deadline:
            raise RuntimeError('la simulación no avanzó')
        time.sleep(0.2)
    if iterations() != total:
        raise RuntimeError(f'se esperaban {total} iteraciones y hay {iterations()}')
    return total


def read_positions(names, attempts=4):
    """Todas las poses de un solo mensaje. En pausa, repetir la lectura no altera la medida."""
    for attempt in range(attempts):
        poses = parse_pose_info(gz('topic', '-e', '-t', f'/world/{WORLD_NAME}/pose/info', '-n', '1'))
        if all(name in poses for name in names):
            return poses
        time.sleep(1.0)
    raise RuntimeError('Gazebo no informó la pose de todos los objetos')


def wait_ready(server):
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        if server.poll() is not None:
            raise RuntimeError('el servidor de Gazebo terminó al arrancar')
        if f'/world/{WORLD_NAME}/control' in gz('service', '-l'):
            return
        time.sleep(1.0)
    raise RuntimeError('Gazebo no respondió')


def run_engine(engine, case_list, world_path, log):
    server = subprocess.Popen(
        ['ruby', gz_executable(), 'sim', '-s', '-v', '3', world_path,
         '--physics-engine', ENGINES[engine], '--force-version', GZ_VERSION],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        wait_ready(server)
        samples = {c['name']: [] for c in case_list}
        total = 0
        for i in range(3):
            total = advance(SETTLE_S if i == 0 else DT_S, total)
            time.sleep(1.0)     # margen para que se publiquen las poses del último paso
            poses = read_positions(samples)
            for name in samples:
                samples[name].append(poses[name])
        return [{**c, **measure(samples[c['name']], c['angle_deg'], DT_S)} for c in case_list]
    finally:
        if server.poll() is None:
            os.killpg(server.pid, signal.SIGINT)
            try:
                server.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--engine', choices=[*ENGINES, 'ambos'], default='ambos')
    parser.add_argument('--object-file', default='')
    parser.add_argument('--output', default='', help='carpeta donde guardar el informe Markdown')
    args = parser.parse_args()
    # Una señal de terminación debe pasar por el `finally` que cierra el servidor de Gazebo.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))

    try:
        ensure_no_controller_running()
    except RuntimeError as error:
        print(error)
        return 1

    obj = load_object(args.object_file)
    case_list = cases()
    sections = []
    with tempfile.TemporaryDirectory(prefix='friccion_') as tmp:
        world_path = os.path.join(tmp, 'friccion.sdf')
        with open(world_path, 'w', encoding='utf-8') as f:
            f.write(build_incline_world(case_list, obj))
        for engine in (ENGINES if args.engine == 'ambos' else [args.engine]):
            log_path = os.path.join(tmp, f'{engine}.log')
            print(f'Midiendo {len(case_list)} casos con {engine}...', flush=True)
            with open(log_path, 'w', encoding='utf-8') as log:
                try:
                    results = run_engine(engine, case_list, world_path, log)
                except (RuntimeError, ValueError, subprocess.TimeoutExpired) as error:
                    log.flush()
                    with open(log_path, encoding='utf-8') as written:
                        print(written.read()[-3000:])
                    print(f'FALLA ({engine}): {error}')
                    return 1
            sections.append(report(engine, results))
            for name, (matches, worst) in rule_fit(results).items():
                print(f'  {name:21s} {matches:2d}/{len(results)} casos, error máx de μ {worst:.3f}')

    header = (f"# Fricción en plano inclinado\n\nObjeto: {obj['name']}, caja {obj['size']} m, "
              f"{obj['mass']} kg (provisional). Paso {STEP_S} s.\n\n")
    text = header + '\n'.join(sections)
    if args.output:
        os.makedirs(args.output, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        path = os.path.join(args.output, f'{stamp}_friccion.md')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)
        print('Informe:', path)
    else:
        print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
