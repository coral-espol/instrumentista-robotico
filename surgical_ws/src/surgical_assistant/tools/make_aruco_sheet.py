#!/usr/bin/env python3
"""Genera una hoja A4 imprimible de marcadores ArUco para calibrar la cámara cenital.

    python3 tools/make_aruco_sheet.py --out calib/hoja_aruco.png --ids 0 1 2 3 4 5 6 7 --size-mm 50

IMPRÍMELA AL 100 % (sin "ajustar a página") y comprueba con una regla que la barra de escala mide 100 mm.
Pégala plana (cartón rígido o vidrio); un papel arrugado introduce error de altura.
El centro del marcador es el punto que debes medir en el marco base (toca el centro con la punta del TCP).
Usa varias hojas / posiciones para cubrir TODA la zona de trabajo, sobre todo hacia los bordes de la imagen.
Con --template-csv escribe una plantilla id,x,y,z para rellenar con las medidas en la base.
"""
import argparse
import sys

import cv2
import numpy as np

A4_MM = (210.0, 297.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True, help='PNG de salida')
    ap.add_argument('--ids', nargs='+', type=int, default=list(range(8)))
    ap.add_argument('--dict', default='DICT_4X4_50')
    ap.add_argument('--size-mm', type=float, default=50.0, help='lado del marcador (cuadro negro) en mm')
    ap.add_argument('--margin-mm', type=float, default=12.0, help='margen blanco mínimo entre marcadores')
    ap.add_argument('--dpi', type=int, default=300)
    ap.add_argument('--template-csv', help='escribe una plantilla id,x,y,z (comentada) para rellenar')
    args = ap.parse_args()

    if not hasattr(cv2, 'aruco') or not hasattr(cv2.aruco, args.dict):
        raise SystemExit('cv2.aruco no disponible o diccionario desconocido (instala opencv-contrib-python).')
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict))
    ppm = args.dpi / 25.4                                   # píxeles por mm
    w, h = (int(round(v * ppm)) for v in A4_MM)
    sheet = np.full((h, w), 255, np.uint8)
    side = int(round(args.size_mm * ppm))
    pitch = args.size_mm + args.margin_mm
    cols = max(1, int((A4_MM[0] - 2 * args.margin_mm + args.margin_mm) // pitch))
    rows_fit = int((A4_MM[1] - 2 * args.margin_mm - 25 + args.margin_mm) // (pitch + 6))
    if len(args.ids) > cols * rows_fit:
        raise SystemExit(f'No caben {len(args.ids)} marcadores de {args.size_mm} mm en una A4 '
                         f'(máx. {cols * rows_fit}). Reduce --size-mm o divide en varias hojas.')
    x0 = (A4_MM[0] - (cols * args.size_mm + (cols - 1) * args.margin_mm)) / 2
    placed = []
    for i, mid in enumerate(args.ids):
        r, c = divmod(i, cols)
        xm = x0 + c * pitch
        ym = args.margin_mm + r * (pitch + 6)
        px0, py0 = int(round(xm * ppm)), int(round(ym * ppm))
        sheet[py0:py0 + side, px0:px0 + side] = cv2.aruco.generateImageMarker(dic, mid, side)
        cv2.putText(sheet, f'ID {mid}', (px0, py0 + side + int(5 * ppm)), cv2.FONT_HERSHEY_SIMPLEX,
                    ppm / 9.0, 0, max(1, int(ppm / 8)), cv2.LINE_AA)
        placed.append((mid, xm + args.size_mm / 2, ym + args.size_mm / 2))

    # barra de escala de 100 mm y texto de ayuda en el pie
    yb = int((A4_MM[1] - 18) * ppm)
    xb = int(args.margin_mm * ppm)
    cv2.line(sheet, (xb, yb), (xb + int(100 * ppm), yb), 0, max(2, int(ppm / 6)))
    for t in (0, 100):
        cv2.line(sheet, (xb + int(t * ppm), yb - int(3 * ppm)), (xb + int(t * ppm), yb + int(3 * ppm)), 0,
                 max(2, int(ppm / 6)))
    cv2.putText(sheet, f'Imprimir al 100% - esta barra debe medir 100 mm | {args.dict} | lado {args.size_mm:g} mm',
                (xb, yb + int(9 * ppm)), cv2.FONT_HERSHEY_SIMPLEX, ppm / 11.0, 0, max(1, int(ppm / 12)),
                cv2.LINE_AA)
    cv2.imwrite(args.out, sheet, [cv2.IMWRITE_PNG_COMPRESSION, 6])
    print(f'Hoja escrita en {args.out} ({w}x{h} px a {args.dpi} dpi), {len(placed)} marcadores.')

    if args.template_csv:
        with open(args.template_csv, 'w', encoding='utf-8') as f:
            f.write('# Centro de cada marcador en link_base, en METROS. Descomenta y rellena cada fila.\n'
                    '# (Posición en la hoja, solo de referencia: esquina sup. izq. de la A4, en mm)\n'
                    'id,x,y,z\n')
            for mid, xc, yc in placed:
                f.write(f'# {mid},  ?,  ?,  ?     (hoja: x={xc:.1f} y={yc:.1f} mm)\n')
        print(f'Plantilla: {args.template_csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
