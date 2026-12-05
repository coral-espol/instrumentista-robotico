"""Configuración de RViz2: la oficial de UFACTORY más la capa de zonas de la celda (sin modificarla)."""
from __future__ import annotations

from tempfile import NamedTemporaryFile

import yaml

ZONES_TOPIC = '/celda/zonas'


def add_zone_display(rviz_text: str) -> str:
    config = yaml.safe_load(rviz_text)
    config['Visualization Manager']['Displays'].append({
        'Class': 'rviz_default_plugins/MarkerArray',
        'Name': 'Zonas de la celda',
        'Enabled': True,
        'Value': True,
        'Topic': {'Value': ZONES_TOPIC, 'Depth': 1, 'History Policy': 'Keep Last',
                  'Reliability Policy': 'Reliable', 'Durability Policy': 'Transient Local'},
    })
    return yaml.safe_dump(config, sort_keys=False)


def write_rviz_config() -> str:
    import os

    from ament_index_python.packages import get_package_share_directory
    source = os.path.join(get_package_share_directory('xarm_moveit_config'), 'rviz', 'moveit.rviz')
    with open(source, 'r', encoding='utf-8') as f:
        text = add_zone_display(f.read())
    with NamedTemporaryFile('w', prefix='celda_', suffix='.rviz', delete=False) as out:
        out.write(text)
        return out.name
