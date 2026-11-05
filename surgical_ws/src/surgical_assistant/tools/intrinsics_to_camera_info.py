#!/usr/bin/env python3
"""Convierte parametros_intrinsecos.yaml (calibracion_intrinseca.py) al YAML `camera_info` de ROS.

El driver de la cámara (usb_cam / v4l2_camera) lo carga con su parámetro `camera_info_url` y publica
/camera_info con la K y la distorsión (plumb_bob, orden OpenCV k1 k2 p1 p2 k3). La imagen que publica el
driver sigue DISTORSIONADA: los nodos de visión corrigen la distorsión punto a punto (cv2.undistortPoints),
por eso la matriz de rectificación es la identidad y P = [K | 0].

Uso:
    python3 tools/intrinsics_to_camera_info.py \
        --in ~/calibracion_camera/resultados_calibracion/parametros_intrinsecos.yaml \
        --out config/mx_brio_1920x1080_camera_info.yaml --camera-name mx_brio
"""
import argparse
import sys

import yaml


def load_intrinsics(path):
    with open(path, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f)
    try:
        k = [float(v) for row in d['matriz_camara'] for v in row]
        dist = [float(v) for row in d['coeficientes_distorsion'] for v in row]
        w, h = (int(v) for v in d['resolucion'])
    except (KeyError, TypeError, ValueError) as exc:
        raise SystemExit(f'YAML de intrínsecos inválido ({exc!r}): se esperan matriz_camara, '
                         'coeficientes_distorsion y resolucion.')
    if len(k) != 9:
        raise SystemExit(f'matriz_camara debe tener 9 elementos, tiene {len(k)}.')
    if len(dist) not in (4, 5, 8):
        raise SystemExit(f'coeficientes_distorsion: se esperaban 4, 5 u 8 valores, hay {len(dist)}.')
    return k, dist, w, h


def fmt(values):
    return '[' + ', '.join(repr(float(v)) for v in values) + ']'


def camera_info_yaml(k, dist, w, h, name):
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    model = 'plumb_bob' if len(dist) in (4, 5) else 'rational_polynomial'
    return (f'image_width: {w}\n'
            f'image_height: {h}\n'
            f'camera_name: {name}\n'
            f'camera_matrix:\n  rows: 3\n  cols: 3\n  data: {fmt(k)}\n'
            f'distortion_model: {model}\n'
            f'distortion_coefficients:\n  rows: 1\n  cols: {len(dist)}\n  data: {fmt(dist)}\n'
            f'rectification_matrix:\n  rows: 3\n  cols: 3\n  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n'
            f'projection_matrix:\n  rows: 3\n  cols: 4\n  data: {fmt(p)}\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--in', dest='src', required=True, help='parametros_intrinsecos.yaml')
    ap.add_argument('--out', required=True, help='YAML camera_info de salida')
    ap.add_argument('--camera-name', default='mx_brio')
    args = ap.parse_args()
    k, dist, w, h = load_intrinsics(args.src)
    with open(args.out, 'w', encoding='utf-8') as f:
        f.write(camera_info_yaml(k, dist, w, h, args.camera_name))
    print(f'Escrito {args.out}  ({w}x{h}, {len(dist)} coeficientes). '
          f'El driver debe correr a {w}x{h} y con camera_name: {args.camera_name}', file=sys.stderr)


if __name__ == '__main__':
    main()
