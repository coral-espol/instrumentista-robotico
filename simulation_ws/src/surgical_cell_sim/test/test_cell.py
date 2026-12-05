import os

import pytest

from surgical_cell_sim.cell import load_cell, table_box

CELL = os.path.join(os.path.dirname(__file__), '..', 'config', 'cell.yaml')


def test_table_geometry():
    size, center = table_box(load_cell(CELL)['table'])
    assert size == (0.70, 1.30, 0.025)
    assert center == pytest.approx((0.285, 0.0, -0.0135))
    assert center[2] + size[2] / 2 < 0.0            # no toca la base del robot
    assert center[0] + size[0] / 2 > 0.365          # cubre la zona de instrumental


def test_rejects_bad_size():
    with pytest.raises(ValueError):
        table_box({'size': [0.7, 0.0, 0.025], 'robot_edge_x': 0, 'center_y': 0, 'top_z': 0})
