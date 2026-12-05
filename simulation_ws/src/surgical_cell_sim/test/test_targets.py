import os

import pytest

from surgical_cell_sim.cell import load_cell
from surgical_cell_sim.targets import HEIGHTS, parse_gz_link_position, summarize, zone_targets

CELL = os.path.join(os.path.dirname(__file__), '..', 'config', 'cell.yaml')


def test_targets_stay_inside_their_zone():
    cell = load_cell(CELL)
    for name, z in HEIGHTS.items():
        zone = cell['zones'][name]
        points = zone_targets(zone, z)
        assert len(points) == 5
        for _, (x, y, height) in points:
            assert zone['x'][0] < x < zone['x'][1] and zone['y'][0] < y < zone['y'][1]
            assert height == z


def test_zone_too_small():
    with pytest.raises(ValueError):
        zone_targets({'x': [0.0, 0.05], 'y': [0.0, 0.2]}, 0.2)


def test_parse_gz_pose_ignores_inertial_pose():
    text = """  - Inertial Pose [ XYZ (m) ] [ RPY (rad) ]:
    [0.000000 -0.001940 -0.010200]
  - Pose [ XYZ (m) ] [ RPY (rad) ]:
    [0.199243 -0.000637 0.249305]
    [-3.137160 0.010960 -0.020759]
"""
    assert parse_gz_link_position(text) == pytest.approx((0.199243, -0.000637, 0.249305))


def test_summary_groups_rows():
    rows = [{'tipo': 't', 'prueba': 'p', 'correcta': True, 'error_mm': 1.0, 'error_gazebo_mm': ''},
            {'tipo': 't', 'prueba': 'p', 'correcta': False, 'error_mm': 3.0, 'error_gazebo_mm': ''}]
    assert '| t | p | 1/2 | 2.00 / 3.00 | - |' in summarize(rows)
