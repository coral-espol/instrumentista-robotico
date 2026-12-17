"""Criterios de las pruebas de las cámaras virtuales (sin ROS, para poder probarlos).

Los umbrales son PROVISIONALES: acotan la simulación, no una cámara real.
"""
from __future__ import annotations

import math
from typing import Dict, List, Sequence, Tuple

from surgical_cell_sim.camera import MARKER_Z_M, project, sees

RATE_OK = 0.90                 # a partir de este cociente (recibida / configurada) la frecuencia es correcta
RATE_MIN = 0.70                # por debajo, las imágenes llegan tan espaciadas que se considera una falla
WALL_RATE_MIN = 0.90           # por debajo, la simulación no va en tiempo real
INTRINSICS_TOL = 1e-3          # px
TF_POSITION_TOL_M = 1e-3
TF_ANGLE_TOL_DEG = 0.1
MARKER_CENTER_TOL_PX = 1.5     # error del centro detectado frente al proyectado
MARKER_MARGIN_PX = 30.0        # un marcador más cerca del borde no se exige
MIN_MARKERS = 3                # con menos marcadores detectados no se puede validar la geometría


def rate_hz(stamps_s: Sequence[float]) -> float:
    """Frecuencia media de una lista de instantes, en Hz."""
    if len(stamps_s) < 2 or stamps_s[-1] <= stamps_s[0]:
        return 0.0
    return (len(stamps_s) - 1) / (stamps_s[-1] - stamps_s[0])


def rate_check(sim_hz: float, wall_hz: float, configured_hz: float) -> Tuple[str, str]:
    """('ok' | 'baja' | 'fuera' | 'lenta', texto): compara con la frecuencia configurada.

    Gazebo publica a la frecuencia configurada (se midió con `gz topic -f`), pero con el sistema
    cargado el puente hacia ROS pierde fotogramas: 'baja' avisa de ello sin dar la prueba por fallida.
    """
    text = (f'{sim_hz:.2f} Hz en tiempo de simulación y {wall_hz:.2f} Hz reales '
            f'(configurado {configured_hz:g} Hz)')
    ratio = sim_hz / configured_hz
    if ratio < RATE_MIN or ratio > 2.0 - RATE_OK:
        return 'fuera', text
    if wall_hz < WALL_RATE_MIN * sim_hz:
        return 'lenta', text + ': la simulación no va en tiempo real'
    if ratio < RATE_OK:
        return 'baja', text + ': se pierden fotogramas entre Gazebo y ROS'
    return 'ok', text


def quat_angle_deg(a: Sequence[float], b: Sequence[float]) -> float:
    """Ángulo entre dos cuaterniones (x, y, z, w), en grados."""
    dot = abs(sum(x * y for x, y in zip(a, b)))
    return math.degrees(2.0 * math.acos(min(1.0, dot)))


def pose_error(expected_xyz, expected_quat, got_xyz, got_quat) -> Tuple[float, float]:
    """(error de posición en m, error de orientación en grados)."""
    return math.dist(expected_xyz, got_xyz), quat_angle_deg(expected_quat, got_quat)


def intrinsics_error(info_k: Sequence[float], camera: Dict) -> float:
    """Mayor diferencia (px) entre la K publicada y la configurada."""
    s = camera['sensor']
    expected = (s['fx'], 0.0, s['cx'], 0.0, s['fy'], s['cy'], 0.0, 0.0, 1.0)
    return max(abs(a - b) for a, b in zip(info_k, expected))


def marker_points(config: Dict, table_top_z: float) -> Dict[int, Tuple[float, float, float]]:
    """Centro de cada marcador en frame_id (la imagen lo muestra a MARKER_Z_M sobre la mesa)."""
    items = (config.get('markers') or {}).get('items', [])
    return {int(i['id']): (float(i['xy'][0]), float(i['xy'][1]), table_top_z + MARKER_Z_M)
            for i in items}


def expected_markers(camera: Dict, markers: Dict[int, Tuple[float, float, float]]) -> List[int]:
    """Marcadores que la cámara debe ver entera: su centro, al menos MARKER_MARGIN_PX dentro."""
    return sorted(i for i, p in markers.items() if sees(camera, p, MARKER_MARGIN_PX))


def center_errors(camera: Dict, detected: Dict[int, Tuple[float, float]],
                  markers: Dict[int, Tuple[float, float, float]]) -> Dict[int, float]:
    """Error en píxeles del centro detectado frente al proyectado con el modelo ideal."""
    out = {}
    for marker_id, (u, v) in detected.items():
        if marker_id in markers:
            pu, pv, _ = project(camera, markers[marker_id])
            out[marker_id] = math.hypot(u - pu, v - pv)
    return out
