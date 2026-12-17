"""Comprueba las cámaras virtuales: imágenes, CameraInfo, frecuencia, TF y marcadores ArUco.

    ros2 run surgical_cell_sim verify_cameras [--config camera.yaml] [--duration 8] [--save DIR] [--output DIR]

Requiere lite6_cell_gazebo.launch.py cameras:=true (con el mismo --config si se usó camera_file).
Las imágenes se reciben por ROS 2 como lo haría cualquier nodo de visión. Los marcadores se detectan
con la herramienta de calibración del proyecto (surgical_assistant.extrinsics), que además recupera la
pose de la cámara a partir de ellos y se compara con la configurada.
"""
import argparse
import datetime
import os
import sys
import time
from typing import Dict, List

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from surgical_cell_sim import camera_check as check
from surgical_cell_sim.camera import load_cameras, matrix_quaternion, optical_rotation, tf_chain
from surgical_cell_sim.cell import load_cell
from surgical_cell_sim.gripper_check import FAIL, PASS, WARN

BENCH_FRAME_TIMEOUT_S = 30.0


class Collector(Node):
    def __init__(self, cameras):
        super().__init__('verify_cameras')
        self.cameras = cameras
        self.images = {c['name']: [] for c in cameras}      # (stamp_s, wall_s)
        self.last_image = {}
        self.info = {}
        self.tf = Buffer()
        self._listener = TransformListener(self.tf, self)
        for c in cameras:
            name = c['name']
            self.create_subscription(Image, c['image_topic'], lambda m, n=name: self._image(n, m),
                                     qos_profile_sensor_data)
            self.create_subscription(CameraInfo, c['info_topic'], lambda m, n=name: self.info.setdefault(n, m),
                                     qos_profile_sensor_data)

    def _image(self, name, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.images[name].append((stamp, time.monotonic()))
        self.last_image[name] = msg


def evaluate(node, config, cell, save_dir):
    """Devuelve [(cámara, comprobación, estado, detalle)]."""
    rows = []
    bridge = CvBridge()
    markers = check.marker_points(config, float(cell['table']['top_z']))
    for camera in config['cameras']:
        name, s = camera['name'], camera['sensor']

        def add(label, status, detail):
            rows.append((name, label, status, detail))

        frames = node.images[name]
        msg = node.last_image.get(name)
        if msg is None:
            add('imagen recibida', FAIL, f"sin mensajes en {camera['image_topic']}")
            continue
        size_ok = (msg.width, msg.height) == (s['width'], s['height'])
        add('imagen recibida', PASS if size_ok and msg.encoding == 'rgb8' else FAIL,
            f'{msg.width}x{msg.height} {msg.encoding}, {len(frames)} mensajes')
        add('frame_id de la imagen', PASS if msg.header.frame_id == camera['optical_frame'] else FAIL,
            f"{msg.header.frame_id!r} (esperado {camera['optical_frame']!r})")

        info = node.info.get(name)
        if info is None:
            add('CameraInfo', FAIL, f"sin mensajes en {camera['info_topic']}")
        else:
            err = check.intrinsics_error(list(info.k), camera)
            good = ((info.width, info.height) == (s['width'], s['height']) and err <= check.INTRINSICS_TOL
                    and not any(info.d) and info.header.frame_id == camera['optical_frame'])
            add('CameraInfo', PASS if good else FAIL,
                f'K igual a la configurada (error máx {err:.2e} px), distorsión {list(info.d)}, '
                f'modelo {info.distortion_model!r}, frame {info.header.frame_id!r}')

        sim_hz = check.rate_hz([f[0] for f in frames])
        wall_hz = check.rate_hz([f[1] for f in frames])
        state, text = check.rate_check(sim_hz, wall_hz, s['rate_hz'])
        add('frecuencia', {'ok': PASS, 'fuera': FAIL, 'lenta': WARN, 'baja': WARN}[state], text)

        chain = tf_chain(config, camera)
        try:
            tf = node.tf.lookup_transform(config['frame_id'], camera['optical_frame'], Time())
            t, r = tf.transform.translation, tf.transform.rotation
            expected_xyz = chain[0]['xyz']
            expected_q = matrix_quaternion(optical_rotation(camera))
            dp, da = check.pose_error(expected_xyz, expected_q, (t.x, t.y, t.z), (r.x, r.y, r.z, r.w))
            add(f"TF {config['frame_id']} → {camera['optical_frame']}",
                PASS if dp <= check.TF_POSITION_TOL_M and da <= check.TF_ANGLE_TOL_DEG else FAIL,
                f'error {1000 * dp:.3f} mm y {da:.4f}°')
        except TransformException as error:
            add(f"TF {config['frame_id']} → {camera['optical_frame']}", FAIL, str(error)[:120])

        if save_dir:
            import cv2
            os.makedirs(save_dir, exist_ok=True)
            path = os.path.join(save_dir, f'{name}.png')
            cv2.imwrite(path, bridge.imgmsg_to_cv2(msg, 'bgr8'))
            add('imagen guardada', PASS, path)

        if markers:
            rows.extend(marker_rows(name, camera, config, bridge.imgmsg_to_cv2(msg, 'bgr8'), markers))
    return rows


def marker_rows(name, camera, config, image, markers):
    from surgical_assistant.extrinsics import aruco_detect, aruco_center_pixel, solve_extrinsics
    s = camera['sensor']
    k = np.array([[s['fx'], 0.0, s['cx']], [0.0, s['fy'], s['cy']], [0.0, 0.0, 1.0]])
    dist = np.zeros(5)
    rows = []
    wanted = check.expected_markers(camera, markers)
    found = aruco_detect(image, config['markers']['dictionary'])
    missing = [i for i in wanted if i not in found]
    # Un marcador que falta puede estar tapado por el brazo (p. ej. M3 desde cam2 con el robot en espera):
    # es una advertencia. Con menos de MIN_MARKERS no hay forma de validar la geometría: falla.
    status = PASS if wanted and not missing else (WARN if len(found) >= check.MIN_MARKERS else FAIL)
    rows.append((name, 'marcadores ArUco detectados', status,
                 f'esperados {wanted}, detectados {sorted(found)}'
                 + (f'; faltan {missing}: pueden estar tapados por el robot' if missing else '')))
    centers = {i: tuple(aruco_center_pixel(c, k, dist)) for i, c in found.items()}
    errors = check.center_errors(camera, centers, markers)
    if errors:
        worst = max(errors.values())
        rows.append((name, 'centro de los marcadores', PASS if worst <= check.MARKER_CENTER_TOL_PX else FAIL,
                     'error frente a la proyección ideal: '
                     + ', '.join(f'M{i} {e:.2f} px' for i, e in sorted(errors.items()))))
    usable = sorted(i for i in found if i in markers)
    if len(usable) >= 4:
        pts = np.array([markers[i] for i in usable])
        px = np.array([centers[i] for i in usable])
        res = solve_extrinsics(px, pts, k, dist, image_size=(s['width'], s['height']), loo=False)
        dp, da = check.pose_error(camera['xyz'], matrix_quaternion(optical_rotation(camera)),
                                  tuple(float(v) for v in res.t_bc), tuple(float(v) for v in res.quat_xyzw))
        rows.append((name, 'pose recuperada de los marcadores', 'info',
                     f'con {len(usable)} marcadores coplanares: posición a {1000 * dp:.1f} mm y '
                     f'orientación a {da:.2f}° de la configurada (el ajuste solo mide el plano de la mesa)'))
    else:
        rows.append((name, 'pose recuperada de los marcadores', WARN,
                     f'{len(usable)} marcadores visibles; se necesitan 4'))
    return rows


def markdown(rows: List, config: Dict, duration: float) -> str:
    out = ['# Pruebas de las cámaras virtuales', '',
           f"Fecha: {datetime.datetime.now():%Y-%m-%d %H:%M}. Observación de {duration:g} s. "
           'Resultados de simulación: no describen las cámaras reales.', '',
           '| Cámara | Comprobación | Estado | Detalle |', '|---|---|---|---|']
    out += [f'| {c} | {label} | {status} | {detail} |' for c, label, status, detail in rows]
    fails = sum(r[2] == FAIL for r in rows)
    warns = sum(r[2] == WARN for r in rows)
    out += ['', f'Fallas: {fails}. Advertencias: {warns}.']
    return '\n'.join(out) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default='')
    parser.add_argument('--duration', type=float, default=8.0)
    parser.add_argument('--save', default='', help='carpeta donde guardar la última imagen de cada cámara')
    parser.add_argument('--output', default='', help='carpeta donde guardar el informe Markdown')
    args = parser.parse_args()

    config = load_cameras(args.config)
    cell = load_cell()
    rclpy.init()
    node = Collector(config['cameras'])
    try:
        deadline = time.monotonic() + BENCH_FRAME_TIMEOUT_S
        while time.monotonic() < deadline and not all(node.last_image.get(c['name'])
                                                      for c in config['cameras']):
            rclpy.spin_once(node, timeout_sec=0.2)
        for frames in node.images.values():     # la observación empieza con la primera imagen
            frames.clear()
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        rows = evaluate(node, config, cell, args.save)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    for camera, label, status, detail in rows:
        print(f'[{status:11s}] {camera} · {label}: {detail}')
    fails = sum(r[2] == FAIL for r in rows)
    print(f'\nFallas: {fails}')
    if args.output:
        os.makedirs(args.output, exist_ok=True)
        path = os.path.join(args.output, f"{datetime.datetime.now():%Y%m%d_%H%M%S}_camaras.md")
        with open(path, 'w', encoding='utf-8') as f:
            f.write(markdown(rows, config, args.duration))
        print('Informe:', path)
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
