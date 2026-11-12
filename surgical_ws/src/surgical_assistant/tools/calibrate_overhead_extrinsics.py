#!/usr/bin/env python3
"""Calibración extrínseca de la cámara CENITAL FIJA: pose de la cámara en `link_base` (Paso 2A).

Dos formas de entrada (elige una):

  A) Marcadores ArUco (recomendado). Imprime la hoja con tools/make_aruco_sheet.py, colócala sobre la mesa
     y mide el CENTRO de cada marcador en el marco base (toca el centro con la punta del TCP/pinza y lee la
     pose del efector: `ros2 run tf2_ros tf2_echo link_base link_eef`). Guarda id,x,y,z (m) en un CSV.

         python3 tools/calibrate_overhead_extrinsics.py \
             --camera-info config/mx_brio_1920x1080_camera_info.yaml \
             --images calib/cenital_*.png --markers calib/marcadores_base.csv \
             --out config/overhead_extrinsics.yaml --debug-image calib/debug.png

  B) Correspondencias manuales: CSV u,v,x,y,z (píxel de la imagen ORIGINAL y punto en la base, en metros).

         python3 tools/calibrate_overhead_extrinsics.py \
             --camera-info config/mx_brio_1920x1080_camera_info.yaml \
             --correspondences calib/puntos.csv --image-size 1920 1080 --out config/overhead_extrinsics.yaml

Las imágenes deben tener EXACTAMENTE la resolución de los intrínsecos (1920x1080) y el mismo foco bloqueado.
Con varias imágenes (cámara quieta) se promedia el centro de cada marcador. El YAML de salida lo lee
launch/camera_tf.launch.py para publicar la TF estática link_base → cámara.
"""
import argparse
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))

import cv2  # noqa: E402
import yaml  # noqa: E402

from surgical_assistant import extrinsics as ex  # noqa: E402


def expand(patterns):
    files = []
    for p in patterns:
        files += sorted(glob.glob(os.path.expanduser(p))) or [p]
    return files


def draw_debug(img, res, px, pts, k, dist, labels):
    """Dibuja píxel medido (verde) y punto reproyectado con la pose estimada (rojo); la línea muestra el error."""
    r_cb = res.r_bc.T
    cam = pts @ r_cb.T + (-r_cb @ res.t_bc)
    proj = ex.redistort(cam[:, :2] / cam[:, 2:3], k, dist)
    out = img.copy()
    for i, (m, p) in enumerate(zip(px, proj)):
        cv2.line(out, tuple(int(v) for v in m), tuple(int(v) for v in p), (0, 255, 255), 2)
        cv2.circle(out, tuple(int(v) for v in m), 9, (0, 200, 0), 2)
        cv2.drawMarker(out, tuple(int(v) for v in p), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(out, str(labels[i]), (int(m[0]) + 12, int(m[1]) - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (255, 0, 0), 2, cv2.LINE_AA)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera-info', required=True, help='camera_info YAML o parametros_intrinsecos.yaml')
    ap.add_argument('--images', nargs='+', help='imágenes con marcadores ArUco (acepta comodines)')
    ap.add_argument('--markers', help='CSV id,x,y,z con el centro de cada marcador en link_base [m]')
    ap.add_argument('--dict', default='DICT_4X4_50', help='diccionario ArUco (por defecto DICT_4X4_50)')
    ap.add_argument('--correspondences', help='CSV u,v,x,y,z (alternativa a --images/--markers)')
    ap.add_argument('--image-size', nargs=2, type=int, metavar=('W', 'H'),
                    help='tamaño de imagen, solo para --correspondences (por defecto el de los intrínsecos)')
    ap.add_argument('--parent', default='link_base')
    ap.add_argument('--child', default='overhead_camera_optical_frame')
    ap.add_argument('--out', help='YAML de salida con la pose (lo usa camera_tf.launch.py)')
    ap.add_argument('--debug-image', help='PNG con medido (verde) vs reproyectado (rojo); requiere --images')
    ap.add_argument('--no-loo', action='store_true', help='omite la validación cruzada')
    args = ap.parse_args()

    k, dist, size = ex.load_camera_model(args.camera_info)
    img0 = None
    labels = None
    if args.correspondences:
        px, pts = ex.load_correspondences_csv(args.correspondences)
        size = tuple(args.image_size) if args.image_size else size
    elif args.images and args.markers:
        files = expand(args.images)
        imgs = []
        for f in files:
            im = cv2.imread(f)
            if im is None:
                raise SystemExit(f'No se pudo leer la imagen: {f}')
            if (im.shape[1], im.shape[0]) != tuple(size):
                raise SystemExit(f'{f}: la imagen es {im.shape[1]}x{im.shape[0]} pero los intrínsecos son '
                                 f'{size[0]}x{size[1]}. Captura a la resolución de la calibración.')
            imgs.append(im)
        px, pts, info = ex.aruco_correspondences(imgs, ex.load_markers_csv(args.markers), k, dist, args.dict)
        img0 = imgs[0]
        labels = info['ids']
        print(f'Imágenes: {len(imgs)}  |  marcadores usados: {info["ids"]}')
        if info['missing']:
            print(f'  En el CSV pero NO detectados: {info["missing"]}')
        if info['unknown']:
            print(f'  Detectados pero SIN coordenadas en el CSV (ignorados): {info["unknown"]}')
        if not info['ids']:
            raise SystemExit('No se detectó ningún marcador del CSV. Revisa el diccionario (--dict), el foco y la luz.')
    else:
        ap.error('usa --images + --markers, o bien --correspondences')

    try:
        res = ex.solve_extrinsics(px, pts, k, dist, size, loo=not args.no_loo)
    except ValueError as exc:
        raise SystemExit(f'Error: {exc}')
    print()
    print(ex.format_report(res, labels))

    d = ex.result_to_dict(res, args.parent, args.child, os.path.basename(args.camera_info))
    print('\nTF estática equivalente (para probar sin launch):\n  ' + ex.static_tf_command(d))
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as f:
            yaml.safe_dump(d, f, sort_keys=False, allow_unicode=True)
        print(f'\nEscrito {args.out}')
    if args.debug_image:
        if img0 is None:
            print('--debug-image requiere --images; se omite.', file=sys.stderr)
        else:
            cv2.imwrite(args.debug_image, draw_debug(img0, res, px, pts, k, dist, labels))
            print(f'Imagen de diagnóstico: {args.debug_image}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
