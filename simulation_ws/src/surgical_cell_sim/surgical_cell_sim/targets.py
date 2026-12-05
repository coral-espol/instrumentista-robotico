"""Objetivos y utilidades de las pruebas de la celda (sin ROS, para poder probarlos)."""
from __future__ import annotations

import re
from typing import Dict, List, Tuple

Point = Tuple[float, float, float]
INSET_M = 0.05                       # margen respecto al borde de cada zona
HEIGHTS = {'zona_instrumental': 0.18, 'zona_entrega': 0.30}   # altura de link_eef (provisional)


def zone_targets(zone: Dict, z: float, inset: float = INSET_M) -> List[Tuple[str, Point]]:
    """Centro y cuatro puntos interiores de la zona, a la altura z."""
    (x0, x1), (y0, y1) = zone['x'], zone['y']
    if x1 - x0 < 2 * inset or y1 - y0 < 2 * inset:
        raise ValueError('la zona es más pequeña que el doble del margen')
    xs, ys = (x0 + inset, x1 - inset), (y0 + inset, y1 - inset)
    points = [('centro', ((x0 + x1) / 2, (y0 + y1) / 2, z))]
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            name = f"{('cerca', 'lejos')[i]}-{('derecha', 'izquierda')[j]}"
            points.append((name, (x, y, z)))
    return [(n, tuple(round(v, 4) for v in p)) for n, p in points]


def parse_gz_link_position(text: str) -> Point:
    """Posición del eslabón en la salida de `gz model -m <modelo> -l <eslabón>`."""
    lines = text.splitlines()
    starts = [i for i, line in enumerate(lines) if re.match(r'^\s*- Pose \[ XYZ', line)]
    if not starts:
        raise ValueError('la salida de gz no contiene la pose del eslabón')
    values = re.findall(r'-?\d+\.\d+(?:e-?\d+)?', lines[starts[-1] + 1])
    return tuple(float(v) for v in values[:3])


def summarize(rows: List[Dict]) -> str:
    """Tabla Markdown agrupada por prueba: aciertos y errores medio y máximo."""
    groups: Dict[Tuple[str, str], List[Dict]] = {}
    for row in rows:
        groups.setdefault((row['tipo'], row['prueba']), []).append(row)

    def stats(items, key):
        values = [r[key] for r in items if isinstance(r.get(key), (int, float))]
        return f'{sum(values) / len(values):.2f} / {max(values):.2f}' if values else '-'

    out = ['| Tipo | Prueba | Correctas | Error posición medio/máx (mm) | Error en Gazebo medio/máx (mm) |',
           '|---|---|---|---|---|']
    for (kind, name), items in groups.items():
        passed = sum(bool(r['correcta']) for r in items)
        out.append(f"| {kind} | {name} | {passed}/{len(items)} | {stats(items, 'error_mm')} "
                   f"| {stats(items, 'error_gazebo_mm')} |")
    return '\n'.join(out) + '\n'
