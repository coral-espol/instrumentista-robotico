"""Calibración extrínseca base ← cámara para la cámara CENITAL FIJA (eye-to-hand). Sin ROS.

Entrada : correspondencias píxel (u, v) ↔ punto 3D (x, y, z) en el marco base del robot, en metros.
          Se obtienen de marcadores ArUco cuyo centro se midió en la base (o tocó con el TCP del robot).
Salida  : pose de la cámara en `link_base` = la TF que publica static_transform_publisher.

Convenciones
  * solvePnP resuelve base→cámara:  X_cam = R_cb · X_base + t_cb
  * La TF es la inversa:  R_bc = R_cbᵀ  y  t_bc = −R_cbᵀ·t_cb  (= origen de la cámara en base).
  * Cámara en marco óptico: x derecha, y abajo, z hacia adelante.
Internamente se trabaja con coordenadas normalizadas sin distorsión (cv2.undistortPoints con K y D), de
modo que el modelo de lente de la calibración intrínseca se aplica una sola vez y de forma consistente.
"""
from __future__ import annotations

import csv
import datetime
import math
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import yaml


# ----------------------------------------------------------------------------------------------
# Rotaciones (sin dependencias del resto del paquete)
# ----------------------------------------------------------------------------------------------
def matrix_to_quat(r) -> Tuple[float, float, float, float]:
    """Matriz de rotación 3x3 → cuaternión (x, y, z, w), con w ≥ 0 (método de Shepperd)."""
    m = np.asarray(r, dtype=float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    q = (x / n, y / n, z / n, w / n)
    return q if q[3] >= 0.0 else (-q[0], -q[1], -q[2], -q[3])


def matrix_to_rpy(r) -> Tuple[float, float, float]:
    """R = Rz(yaw)·Ry(pitch)·Rx(roll) (convención de tf/URDF). Devuelve (roll, pitch, yaw) en rad."""
    m = np.asarray(r, dtype=float)
    return (math.atan2(m[2, 1], m[2, 2]),
            -math.asin(max(-1.0, min(1.0, m[2, 0]))),
            math.atan2(m[1, 0], m[0, 0]))


# ----------------------------------------------------------------------------------------------
# Intrínsecos
# ----------------------------------------------------------------------------------------------
def load_camera_model(path: str):
    """Lee K, D y tamaño. Acepta el YAML `camera_info` de ROS o el parametros_intrinsecos.yaml original."""
    with open(path, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f)
    if 'camera_matrix' in d:
        k = np.array(d['camera_matrix']['data'], float).reshape(3, 3)
        dist = np.array(d['distortion_coefficients']['data'], float).reshape(-1)
        size = (int(d['image_width']), int(d['image_height']))
    elif 'matriz_camara' in d:
        k = np.array(d['matriz_camara'], float).reshape(3, 3)
        dist = np.array(d['coeficientes_distorsion'], float).reshape(-1)
        size = (int(d['resolucion'][0]), int(d['resolucion'][1]))
    else:
        raise ValueError(f'{path}: no es un camera_info de ROS ni un parametros_intrinsecos.yaml')
    return k, dist, size


def to_normalized(px, k, dist) -> np.ndarray:
    """Píxeles (N,2) → coordenadas normalizadas sin distorsión (N,2)."""
    p = np.asarray(px, dtype=np.float64).reshape(-1, 1, 2)
    return cv2.undistortPoints(p, np.asarray(k, np.float64), np.asarray(dist, np.float64)).reshape(-1, 2)


def redistort(xn, k, dist) -> np.ndarray:
    """Coordenadas normalizadas (N,2) → píxeles (N,2) aplicando la distorsión."""
    xn = np.asarray(xn, dtype=np.float64).reshape(-1, 2)
    pts = np.column_stack([xn, np.ones(len(xn))])
    px, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), np.asarray(k, np.float64), np.asarray(dist, np.float64))
    return px.reshape(-1, 2)


# ----------------------------------------------------------------------------------------------
# Resolución de la pose
# ----------------------------------------------------------------------------------------------
_EYE = np.eye(3)


def _plane_frame(pts: np.ndarray):
    c = pts.mean(axis=0)
    _, s, vt = np.linalg.svd(pts - c, full_matrices=False)
    if np.linalg.det(vt) < 0:
        vt[2] *= -1.0
    return c, vt, s


def is_planar(pts: np.ndarray, tol_m: float = 0.005) -> bool:
    """True si la desviación típica fuera del plano de mejor ajuste es < tol_m (3+ puntos no colineales)."""
    if len(pts) < 3:
        return False
    _, _, s = _plane_frame(pts)
    return bool(s[2] / math.sqrt(len(pts)) < tol_m)


def _reproj_rms_norm(r_cb, t_cb, pts, xn) -> float:
    cam = pts @ r_cb.T + t_cb
    proj = cam[:, :2] / cam[:, 2:3]
    return float(np.sqrt(np.mean(np.sum((proj - xn) ** 2, axis=1))))


def _candidates_planar(xn, pts):
    """Soluciones IPPE (hasta 2) para puntos coplanares, respecto al marco base.

    Devuelve [(R_cb, t_cb, (rms_sin_refinar, R_cb_sin_refinar))]. El error SIN refinar es el que distingue las dos soluciones:
    tras el refinamiento LM la segunda suele colapsar sobre la primera y ya no sirve para detectar ambigüedad.
    """
    c, vt, _ = _plane_frame(pts)
    local = (pts - c) @ vt.T
    local[:, 2] = 0.0                       # proyecta el ruido de z al plano de mejor ajuste
    obj = np.ascontiguousarray(local.reshape(-1, 1, 3), dtype=np.float64)
    img = np.ascontiguousarray(xn.reshape(-1, 1, 2), dtype=np.float64)
    _, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, img, _EYE, None, flags=cv2.SOLVEPNP_IPPE)
    out = []
    for rv, tv in zip(rvecs, tvecs):
        r0, _ = cv2.Rodrigues(rv)
        r_raw = r0 @ vt
        raw = _reproj_rms_norm(r_raw, tv.reshape(3) - r_raw @ c, pts, xn)
        rv, tv = cv2.solvePnPRefineLM(obj, img, _EYE, None, rv.copy(), tv.copy())
        r_cl, _ = cv2.Rodrigues(rv)
        r_cb = r_cl @ vt
        out.append((r_cb, tv.reshape(3) - r_cb @ c, (raw, r_raw)))
    return out


def _candidates_general(xn, pts):
    obj = np.ascontiguousarray(pts.reshape(-1, 1, 3), dtype=np.float64)
    img = np.ascontiguousarray(xn.reshape(-1, 1, 2), dtype=np.float64)
    ok, rv, tv = cv2.solvePnP(obj, img, _EYE, None, flags=cv2.SOLVEPNP_EPNP)
    if not ok:
        raise RuntimeError('solvePnP no convergió')
    rv, tv = cv2.solvePnPRefineLM(obj, img, _EYE, None, rv, tv)
    r_cb, _ = cv2.Rodrigues(rv)
    return [(r_cb, tv.reshape(3), None)]


def _rot_angle_deg(a, b) -> float:
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(a.T @ b) - 1.0) / 2.0))))


def _fit(xn, pts, planar: bool):
    """Devuelve (R_cb, t_cb, rms_normalizado, ambiguo).

    ambiguo = (solo coplanares) las dos soluciones IPPE sin refinar difieren de forma apreciable
    (> 1° de rotación) y su error de reproyección es parecido (cociente < 1.5): los datos no deciden cuál es la real.
    """
    cands = _candidates_planar(xn, pts) if planar else _candidates_general(xn, pts)
    scored = sorted(((_reproj_rms_norm(r, t, pts, xn), r, t, raw) for r, t, raw in cands), key=lambda c: c[0])
    best = scored[0]
    ambiguous = False
    if planar and len(cands) > 1:
        (e0, r0), (e1, r1) = sorted((c[2] for c in cands), key=lambda c: c[0])[:2]
        ambiguous = bool(_rot_angle_deg(r0, r1) > 1.0 and e0 > 0 and e1 / e0 < 1.5)
    return best[1], best[2], best[0], ambiguous


def _plane_errors_mm(r_bc, t_bc, xn, pts) -> np.ndarray:
    """Error XY (mm) al reproyectar cada píxel sobre el plano z = z_del_punto con la pose estimada."""
    d = (r_bc @ np.column_stack([xn, np.ones(len(xn))]).T).T
    with np.errstate(divide='ignore', invalid='ignore'):
        s = (pts[:, 2] - t_bc[2]) / d[:, 2]
    hit = t_bc + s[:, None] * d
    err = np.linalg.norm(hit[:, :2] - pts[:, :2], axis=1) * 1000.0
    err[~np.isfinite(err) | (s <= 0)] = np.nan
    return err


@dataclass
class ExtrinsicsResult:
    r_bc: np.ndarray
    t_bc: np.ndarray
    quat_xyzw: Tuple[float, float, float, float]
    rpy: Tuple[float, float, float]
    planar: bool
    n: int
    rms_px: float                       # error de reproyección (píxeles equivalentes)
    plane_err_mm: np.ndarray            # por punto, con todos los puntos en el ajuste
    loo_err_mm: Optional[np.ndarray]    # por punto, excluyéndolo del ajuste (validación cruzada)
    tilt_deg: float                     # ángulo entre el eje óptico y la vertical hacia abajo
    height_m: float                     # altura del centro de la cámara sobre el z medio de los puntos
    coverage: Tuple[float, float]       # fracción del ancho y del alto de la imagen cubierta por los puntos
    ambiguous: bool
    warnings: List[str] = field(default_factory=list)

    @property
    def plane_rms_mm(self) -> float:
        return float(np.sqrt(np.nanmean(self.plane_err_mm ** 2)))

    @property
    def loo_rms_mm(self) -> Optional[float]:
        return None if self.loo_err_mm is None else float(np.sqrt(np.nanmean(self.loo_err_mm ** 2)))


def solve_extrinsics(px, pts, k, dist, image_size: Optional[Tuple[int, int]] = None,
                     planar_tol_m: float = 0.005, loo: bool = True) -> ExtrinsicsResult:
    px = np.asarray(px, dtype=np.float64).reshape(-1, 2)
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
    if len(px) != len(pts):
        raise ValueError('px y pts deben tener la misma longitud')
    n = len(px)
    planar = is_planar(pts, planar_tol_m)
    need = 4 if planar else 6
    if n < need:
        raise ValueError(f'Se necesitan al menos {need} puntos para un conjunto '
                         f'{"coplanar" if planar else "no coplanar"} (hay {n}).')

    xn = to_normalized(px, k, dist)
    f_eq = math.sqrt(float(k[0][0]) * float(k[1][1]))
    r_cb, t_cb, rms_n, ambiguous = _fit(xn, pts, planar)
    r_bc = r_cb.T
    t_bc = -r_bc @ t_cb

    loo_err = None
    if loo and n - 1 >= need:
        loo_err = np.full(n, np.nan)
        for i in range(n):
            keep = np.arange(n) != i
            rc, tc, _, _ = _fit(xn[keep], pts[keep], planar)
            loo_err[i] = _plane_errors_mm(rc.T, -rc.T @ tc, xn[i:i + 1], pts[i:i + 1])[0]

    axis = r_bc[:, 2]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -axis[2]))))
    cov = (1.0, 1.0)
    if image_size:
        cov = (float(np.ptp(px[:, 0]) / image_size[0]), float(np.ptp(px[:, 1]) / image_size[1]))

    res = ExtrinsicsResult(r_bc, t_bc, matrix_to_quat(r_bc), matrix_to_rpy(r_bc), planar, n,
                           rms_n * f_eq, _plane_errors_mm(r_bc, t_bc, xn, pts), loo_err, tilt,
                           float(t_bc[2] - pts[:, 2].mean()), cov, ambiguous)
    if n < 8:
        res.warnings.append(f'Pocos puntos ({n}): usa al menos 8, bien repartidos por toda la zona de trabajo.')
    if image_size and min(cov) < 0.4:
        res.warnings.append(f'Los puntos cubren solo {cov[0]:.0%} del ancho y {cov[1]:.0%} del alto de la imagen: '
                            'la pose se extrapola mal fuera de esa zona. Reparte marcadores hacia los bordes.')
    if ambiguous:
        res.warnings.append('Ambigüedad de pose para puntos coplanares: hay dos soluciones con error parecido. '
                            'Añade puntos a otra altura (p. ej. sobre una caja de 5-10 cm) o más puntos.')
    if res.loo_rms_mm is not None and res.loo_rms_mm > 3.0 and res.loo_rms_mm > 2.0 * res.plane_rms_mm:
        res.warnings.append('El error con un punto excluido es mucho mayor que el del ajuste: sospecha de un '
                            'punto mal medido o de datos insuficientes (revisa la columna de validación cruzada).')
    return res


# ----------------------------------------------------------------------------------------------
# Entradas: CSV de correspondencias, CSV de marcadores y detección ArUco
# ----------------------------------------------------------------------------------------------
def _read_csv_rows(path: str) -> List[Dict[str, str]]:
    with open(path, 'r', encoding='utf-8-sig', newline='') as f:
        lines = [ln for ln in f if ln.strip() and not ln.lstrip().startswith('#')]
    return list(csv.DictReader(lines))


def load_correspondences_csv(path: str):
    """CSV con cabecera `u,v,x,y,z` (píxeles y metros). Líneas que empiezan por # se ignoran."""
    rows = _read_csv_rows(path)
    try:
        px = np.array([[float(r['u']), float(r['v'])] for r in rows])
        pts = np.array([[float(r['x']), float(r['y']), float(r['z'])] for r in rows])
    except (KeyError, ValueError) as exc:
        raise ValueError(f'{path}: se esperaba cabecera u,v,x,y,z con números ({exc!r})')
    return px, pts


def load_markers_csv(path: str) -> Dict[int, np.ndarray]:
    """CSV con cabecera `id,x,y,z`: CENTRO de cada marcador en el marco base, en metros."""
    rows = _read_csv_rows(path)
    try:
        return {int(r['id']): np.array([float(r['x']), float(r['y']), float(r['z'])]) for r in rows}
    except (KeyError, ValueError) as exc:
        raise ValueError(f'{path}: se esperaba cabecera id,x,y,z con números ({exc!r})')


def aruco_detect(image_bgr, dict_name: str = 'DICT_4X4_50') -> Dict[int, np.ndarray]:
    """Detecta marcadores ArUco → {id: esquinas (4,2) en píxeles}. Compatible con OpenCV 4.6 y 4.7+."""
    if not hasattr(cv2, 'aruco'):
        raise RuntimeError('Este OpenCV no incluye cv2.aruco (instala opencv-contrib-python).')
    aruco = cv2.aruco
    if not hasattr(aruco, dict_name):
        raise ValueError(f'Diccionario ArUco desconocido: {dict_name}')
    dic = aruco.getPredefinedDictionary(getattr(aruco, dict_name))
    if hasattr(aruco, 'ArucoDetector'):
        params = aruco.DetectorParameters()
        params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        corners, ids, _ = aruco.ArucoDetector(dic, params).detectMarkers(image_bgr)
    else:  # OpenCV < 4.7
        params = aruco.DetectorParameters_create()
        params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        corners, ids, _ = aruco.detectMarkers(image_bgr, dic, parameters=params)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2).astype(np.float64) for i, c in zip(ids.reshape(-1), corners)}


def _diagonals_intersection(c: np.ndarray) -> np.ndarray:
    """Intersección de las diagonales de un cuadrilátero (esquinas TL,TR,BR,BL) = proyección del centro."""
    p1, p3, p2, p4 = c[0], c[2], c[1], c[3]
    a = np.array([[p3[0] - p1[0], -(p4[0] - p2[0])], [p3[1] - p1[1], -(p4[1] - p2[1])]])
    s, _ = np.linalg.solve(a, p2 - p1)
    return p1 + s * (p3 - p1)


def aruco_center_pixel(corners_px: np.ndarray, k, dist) -> np.ndarray:
    """Centro de un marcador en píxeles, exacto bajo perspectiva: las esquinas se pasan al plano
    normalizado (sin distorsión), allí se intersectan las diagonales y el resultado vuelve a píxeles."""
    xn = to_normalized(corners_px, k, dist)
    return redistort(_diagonals_intersection(xn)[None], k, dist)[0]


def aruco_correspondences(images: Sequence, markers: Dict[int, np.ndarray], k, dist,
                          dict_name: str = 'DICT_4X4_50'):
    """Detecta en una o varias imágenes (cámara quieta) y promedia el centro de cada marcador.

    Devuelve (px (N,2), pts (N,3), info) con info = {'ids': [...], 'missing': [...], 'unknown': [...]}.
    """
    acc: Dict[int, List[np.ndarray]] = {}
    for img in images:
        for mid, corners in aruco_detect(img, dict_name).items():
            acc.setdefault(mid, []).append(aruco_center_pixel(corners, k, dist))
    ids = sorted(m for m in acc if m in markers)
    info = {'ids': ids,
            'missing': sorted(m for m in markers if m not in acc),
            'unknown': sorted(m for m in acc if m not in markers)}
    px = np.array([np.mean(acc[m], axis=0) for m in ids]).reshape(-1, 2)
    pts = np.array([markers[m] for m in ids]).reshape(-1, 3)
    return px, pts, info


# ----------------------------------------------------------------------------------------------
# Salida
# ----------------------------------------------------------------------------------------------
def result_to_dict(res: ExtrinsicsResult, parent: str, child: str, camera_info: str = '') -> Dict:
    qx, qy, qz, qw = (float(v) for v in res.quat_xyzw)
    return {
        'parent_frame': parent,
        'child_frame': child,
        'translation': {'x': float(res.t_bc[0]), 'y': float(res.t_bc[1]), 'z': float(res.t_bc[2])},
        'rotation_xyzw': {'x': qx, 'y': qy, 'z': qz, 'w': qw},
        'rpy_rad': [float(v) for v in res.rpy],
        'camera_height_above_points_m': float(res.height_m),
        'tilt_from_vertical_deg': float(res.tilt_deg),
        'fit': {'n_points': int(res.n), 'planar': bool(res.planar), 'rms_px': float(res.rms_px),
                'plane_rms_mm': float(res.plane_rms_mm),
                'plane_max_mm': float(np.nanmax(res.plane_err_mm)),
                'loo_rms_mm': None if res.loo_rms_mm is None else float(res.loo_rms_mm)},
        'calibrated_with': {'camera_info': camera_info,
                            'date': datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')},
    }


def static_tf_command(d: Dict) -> str:
    t, q = d['translation'], d['rotation_xyzw']
    return ('ros2 run tf2_ros static_transform_publisher '
            f"--x {t['x']:.6f} --y {t['y']:.6f} --z {t['z']:.6f} "
            f"--qx {q['x']:.6f} --qy {q['y']:.6f} --qz {q['z']:.6f} --qw {q['w']:.6f} "
            f"--frame-id {d['parent_frame']} --child-frame-id {d['child_frame']}")


def format_report(res: ExtrinsicsResult, labels: Optional[Sequence] = None) -> str:
    lines = [f'Puntos: {res.n} ({"coplanares → IPPE" if res.planar else "no coplanares → EPnP"})',
             f'Error de reproyección: {res.rms_px:.2f} px (equivalentes)',
             f'Error en el plano con todos los puntos: RMS {res.plane_rms_mm:.1f} mm, máx {np.nanmax(res.plane_err_mm):.1f} mm']
    if res.loo_rms_mm is not None:
        lines.append(f'Validación cruzada (un punto fuera): RMS {res.loo_rms_mm:.1f} mm, máx {np.nanmax(res.loo_err_mm):.1f} mm')
    lines += [f'Cámara en base: x={res.t_bc[0]:.4f} y={res.t_bc[1]:.4f} z={res.t_bc[2]:.4f} m '
              f'(altura sobre los puntos {res.height_m * 100:.1f} cm)',
              f'Inclinación del eje óptico respecto a la vertical: {res.tilt_deg:.2f}°',
              f'Cobertura de la imagen: {res.coverage[0]:.0%} ancho × {res.coverage[1]:.0%} alto']
    lines.append('\nPunto   err ajuste [mm]   err validación cruzada [mm]')
    for i in range(res.n):
        name = str(labels[i]) if labels is not None else str(i)
        loo = '-' if res.loo_err_mm is None else f'{res.loo_err_mm[i]:6.1f}'
        lines.append(f'{name:>5}   {res.plane_err_mm[i]:14.1f}   {loo:>10}')
    for w in res.warnings:
        lines.append(f'\n[AVISO] {w}')
    return '\n'.join(lines)


def aruco_dict_cells(dict_name: str) -> int:
    """Celdas por lado de un marcador (bits + borde), p. ej. DICT_4X4_50 → 6."""
    m = re.match(r'DICT_(\d)X\d', dict_name)
    return int(m.group(1)) + 2 if m else 6
