"""Geometría de la celda (sin ROS, para poder probarla)."""
from __future__ import annotations

import os
from typing import Dict, Tuple

import yaml


def default_cell_path() -> str:
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('surgical_cell_sim'), 'config', 'cell.yaml')


def load_cell(path: str = '') -> Dict:
    with open(path or default_cell_path(), 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def table_box(table: Dict) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Devuelve (tamaño, centro) de la caja de la mesa en table['frame_id']."""
    size = tuple(float(v) for v in table['size'])
    if len(size) != 3 or min(size) <= 0.0:
        raise ValueError(f'table.size debe tener 3 valores positivos: {size}')
    center = (float(table['robot_edge_x']) + size[0] / 2.0,
              float(table['center_y']),
              float(table['top_z']) - size[2] / 2.0)
    return size, center


ZONE_THICKNESS = 0.001


def zone_boxes(cell: Dict):
    """[(nombre, datos, tamaño, centro)] de las zonas, como láminas apoyadas sobre la mesa."""
    top = float(cell['table']['top_z'])
    out = []
    for name, zone in cell.get('zones', {}).items():
        (x0, x1), (y0, y1) = zone['x'], zone['y']
        if x1 <= x0 or y1 <= y0:
            raise ValueError(f'zona {name}: cada rango debe ser [mínimo, máximo]')
        size = (float(x1 - x0), float(y1 - y0), ZONE_THICKNESS)
        center = ((x0 + x1) / 2.0, (y0 + y1) / 2.0, top + ZONE_THICKNESS / 2.0)
        out.append((name, zone, size, center))
    return out
