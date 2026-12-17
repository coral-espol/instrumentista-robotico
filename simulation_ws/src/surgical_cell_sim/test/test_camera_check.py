import math
import os

import pytest

from surgical_cell_sim import camera_check as check
from surgical_cell_sim.camera import load_cameras, project
from surgical_cell_sim.cell import load_cell

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
CAMERA = os.path.join(CONFIG, 'camera.yaml')


def test_rate_from_stamps():
    assert check.rate_hz([0.0, 0.1, 0.2, 0.3, 0.4]) == pytest.approx(10.0)
    assert check.rate_hz([1.0]) == 0.0
    assert check.rate_hz([2.0, 2.0]) == 0.0


@pytest.mark.parametrize('sim, wall, expected', [(10.0, 10.0, 'ok'), (9.2, 9.2, 'ok'),
                                                 (8.0, 8.0, 'baja'), (6.0, 6.0, 'fuera'),
                                                 (10.0, 6.0, 'lenta'), (0.0, 0.0, 'fuera'),
                                                 (12.0, 12.0, 'fuera')])
def test_rate_check(sim, wall, expected):
    assert check.rate_check(sim, wall, 10.0)[0] == expected


def test_pose_error_and_quaternion_sign():
    q = (0.0, 0.0, math.sin(0.5), math.cos(0.5))
    assert check.pose_error((0, 0, 0), q, (0.003, 0.004, 0), q) == pytest.approx((0.005, 0.0), abs=1e-6)
    negated = tuple(-v for v in q)                       # q y -q son la misma rotación
    assert check.quat_angle_deg(q, negated) == pytest.approx(0.0, abs=1e-6)
    turned = (0.0, 0.0, math.sin(0.5 + 0.01), math.cos(0.5 + 0.01))
    assert check.quat_angle_deg(q, turned) == pytest.approx(math.degrees(0.02), abs=1e-6)


def test_intrinsics_error_detects_a_wrong_principal_point():
    camera = load_cameras(CAMERA)['cameras'][0]
    s = camera['sensor']
    good = (s['fx'], 0, s['cx'], 0, s['fy'], s['cy'], 0, 0, 1)
    assert check.intrinsics_error(good, camera) == 0.0
    centered = (s['fx'], 0, s['width'] / 2, 0, s['fy'], s['height'] / 2, 0, 0, 1)
    assert check.intrinsics_error(centered, camera) > 50.0     # el valor por defecto de Gazebo no sirve


def test_markers_and_expected_visibility():
    config = load_cameras(CAMERA)
    cell = load_cell(os.path.join(CONFIG, 'cell.yaml'))
    markers = check.marker_points(config, cell['table']['top_z'])
    assert sorted(markers) == [0, 1, 2, 3]
    assert markers[2][2] == pytest.approx(cell['table']['top_z'] + 0.002)
    for camera in config['cameras']:
        assert check.expected_markers(camera, markers) == [0, 1, 2, 3]
    assert check.marker_points({'markers': {}}, 0.0) == {}


def test_center_errors():
    config = load_cameras(CAMERA)
    camera = config['cameras'][0]
    markers = {0: (0.515, 0.10, 0.001)}
    u, v, _ = project(camera, markers[0])
    assert check.center_errors(camera, {0: (u + 3.0, v + 4.0), 9: (0, 0)}, markers) == {0: pytest.approx(5.0)}
