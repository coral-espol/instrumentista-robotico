"""Criterios de aceptación de las pruebas de agarre 5-9 (sin ROS, para poder probarlos).

Cada función recibe muestras tomadas durante la prueba y devuelve un diccionario con las medidas
y `ok`. Las muestras de pose son (tiempo, (x, y, z), (roll, pitch, yaw)) del objeto y de la brida
(`link_eef`) en el mismo marco. Estas funciones no ejecutan ninguna prueba: la batería las usará
cuando exista el gripper real. Los umbrales están en config/grasp_criteria.yaml (provisionales).
"""
from __future__ import annotations

import math
import os
from typing import Dict, List, Sequence, Tuple

import yaml

from surgical_cell_sim.gripper_check import multiply, pose_matrix

Sample = Tuple[float, Sequence[float], Sequence[float]]     # (t, xyz, rpy)
PairSample = Tuple[Sample, Sample]                           # (objeto, brida)

NAMES = {5: 'contacto con el objeto', 6: 'agarre estable', 7: 'elevación', 8: 'transporte entre zonas',
         9: 'liberación'}


def default_criteria_path() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('surgical_cell_sim'), 'config', 'grasp_criteria.yaml')


def load_criteria(path: str = '') -> Dict[str, float]:
    with open(path or default_criteria_path(), 'r', encoding='utf-8') as f:
        criteria = yaml.safe_load(f)['criteria']
    for key, value in criteria.items():
        if float(value) < 0.0:
            raise ValueError(f'criterio negativo: {key} = {value}')
    return {key: float(value) for key, value in criteria.items()}


def _invert(m):
    rot = [[m[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(rot[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return [rot[0] + [t[0]], rot[1] + [t[1]], rot[2] + [t[2]], [0, 0, 0, 1]]


def relative_pose(obj: Sample, flange: Sample):
    """Pose del objeto en el marco de la brida (matriz 4x4)."""
    return multiply(_invert(pose_matrix(flange[1], flange[2])), pose_matrix(obj[1], obj[2]))


def _rotation_angle_deg(a, b) -> float:
    """Ángulo del giro entre las orientaciones de dos matrices 4x4."""
    trace = sum(sum(a[k][i] * b[k][j] * (i == j) for k in range(3)) for i in range(3) for j in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


def drift(pairs: List[PairSample]) -> Tuple[float, float]:
    """(desplazamiento m, giro grados) máximos del objeto respecto a la brida, frente a la primera."""
    first = relative_pose(*pairs[0])
    moves = [math.dist([first[i][3] for i in range(3)], [m[i][3] for i in range(3)])
             for m in map(lambda p: relative_pose(*p), pairs)]
    turns = [_rotation_angle_deg(first, relative_pose(*p)) for p in pairs]
    return max(moves), max(turns)


def _held(pairs: List[PairSample], c: Dict[str, float]) -> Dict:
    if len(pairs) < 2:
        raise ValueError('se necesitan al menos dos muestras')
    move, turn = drift(pairs)
    z0 = pairs[0][0][1][2] - pairs[0][1][1][2]
    drop = max(z0 - (o[1][2] - f[1][2]) for o, f in pairs)
    return {'duracion_s': pairs[-1][0][0] - pairs[0][0][0], 'deriva_m': move, 'giro_deg': turn,
            'caida_m': max(0.0, drop),
            'sostenido': move <= c['max_translation_drift_m'] and turn <= c['max_rotation_drift_deg']
            and drop <= c['max_drop_m']}


def evaluate_contact(closing: List[Tuple[float, float]], close_position: float, tolerance: float,
                     c: Dict[str, float]) -> Dict:
    """Prueba 5. closing: (t, posición de la articulación) durante el cierre.

    Hay contacto si la articulación se detiene antes de la posición cerrada: algo la bloquea. Sin
    sensor de contacto, esa es la única evidencia que da el gripper. Un cierre en vacío llega a la
    posición cerrada y no cuenta.
    """
    if len(closing) < 3:
        raise ValueError('se necesitan al menos tres muestras')
    final = closing[-1][1]
    window = [p for t, p in closing if t >= closing[-1][0] - 0.3]
    still = max(window) - min(window) <= 0.0005
    gap = final - close_position
    return {'hueco_m': gap, 'detenido': still,
            'ok': still and gap > max(tolerance, c['min_gap_m'])}


def evaluate_hold(pairs: List[PairSample], c: Dict[str, float]) -> Dict:
    """Prueba 6: el objeto no se mueve respecto a la brida y no cae durante `hold_s`."""
    result = _held(pairs, c)
    result['ok'] = result['sostenido'] and result['duracion_s'] >= c['hold_s']
    return result


def evaluate_lift(pairs: List[PairSample], c: Dict[str, float]) -> Dict:
    """Prueba 7: el objeto sube al menos `lift_height_m` sin deslizarse en el gripper."""
    result = _held(pairs, c)
    rise = max(o[1][2] for o, _ in pairs) - pairs[0][0][1][2]
    result.update({'elevacion_m': rise, 'ok': result['sostenido'] and rise >= c['lift_height_m']})
    return result


def evaluate_transport(pairs: List[PairSample], zone: Dict, c: Dict[str, float]) -> Dict:
    """Prueba 8: sin deslizarse ni caer, el objeto termina sobre la zona de destino (x e y)."""
    result = _held(pairs, c)
    x, y = pairs[-1][0][1][0], pairs[-1][0][1][1]
    margin = c['zone_margin_m']
    inside = (zone['x'][0] + margin <= x <= zone['x'][1] - margin
              and zone['y'][0] + margin <= y <= zone['y'][1] - margin)
    result.update({'dentro_de_zona': inside, 'ok': result['sostenido'] and inside})
    return result


def evaluate_release(pairs: List[PairSample], c: Dict[str, float]) -> Dict:
    """Prueba 9: tras abrir, el objeto queda en reposo y no sigue a la brida cuando esta se aleja."""
    if len(pairs) < 2:
        raise ValueError('se necesitan al menos dos muestras')
    end = pairs[-1][0][0]
    tail = [o for o, _ in pairs if o[0] >= end - c['settle_s']]
    moved = max(math.dist(o[1], tail[0][1]) for o in tail)
    covered = end - pairs[0][0][0] >= c['settle_s']
    retreat = math.dist(pairs[0][1][1], pairs[-1][1][1])
    followed = retreat >= c['retreat_m'] and math.dist(pairs[0][0][1], pairs[-1][0][1]) >= 0.5 * retreat
    return {'movimiento_final_m': moved, 'brida_se_alejo_m': retreat, 'siguio_a_la_brida': followed,
            'ok': covered and moved <= c['rest_tolerance_m'] and not followed}


def pending_text(number: int, c: Dict[str, float]) -> str:
    """Requisitos y criterio de aceptación de las pruebas 5-9, para el informe."""
    texts = {
        5: ('Gripper real, un instrumento bajo la brida y la pose de agarre. Criterio: al cerrar, la '
            f"articulación se detiene a más de {1000 * c['min_gap_m']:.1f} mm de la posición cerrada."),
        6: (f"Lo anterior. Criterio: durante {c['hold_s']:g} s el objeto se desplaza menos de "
            f"{1000 * c['max_translation_drift_m']:.1f} mm y gira menos de {c['max_rotation_drift_deg']:g}° "
            f"respecto a la brida, y no cae más de {1000 * c['max_drop_m']:.1f} mm."),
        7: (f"Lo anterior. Criterio: el objeto sube al menos {100 * c['lift_height_m']:.0f} cm "
            'cumpliendo los límites de deriva y caída de la prueba 6.'),
        8: ('Lo anterior y una zona de entrega definitiva. Criterio: llega a la zona de entrega '
            f"(margen {100 * c['zone_margin_m']:.0f} cm) cumpliendo los límites de deriva y caída."),
        9: (f"Lo anterior. Criterio: tras abrir, el objeto queda quieto (menos de "
            f"{1000 * c['rest_tolerance_m']:.1f} mm de movimiento en {c['settle_s']:g} s) y no sigue a la "
            f"brida cuando esta se aleja {100 * c['retreat_m']:.0f} cm."),
    }
    return texts[number]
