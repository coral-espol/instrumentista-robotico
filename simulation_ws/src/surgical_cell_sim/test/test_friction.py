import math
import os
import xml.etree.ElementTree as ET

import pytest

from surgical_cell_sim.friction import (G, RULES, build_incline_world, cases, measure,
                                        parse_pose_info, rule_fit)
from surgical_cell_sim.grasp_object import load_object

OBJECT = os.path.join(os.path.dirname(__file__), '..', 'config', 'grasp_object.yaml')


def test_world_has_one_plane_and_object_per_case():
    obj, case_list = load_object(OBJECT), cases()
    world = ET.fromstring(build_incline_world(case_list, obj)).find('world')
    assert len(world.findall('model')) == 2 * len(case_list)


def test_object_touches_its_plane():
    obj = load_object(OBJECT)
    theta = math.radians(30)
    for case in cases(angles=(30,), pairs=((0.5, 0.5),)):
        world = ET.fromstring(build_incline_world([case], obj)).find('world')
        model = world.find(f"model[@name='{case['name']}']")
        x, _, z, _, pitch, _ = (float(v) for v in model.findtext('pose').split())
        normal_distance = x * math.sin(theta) + z * math.cos(theta)
        assert normal_distance == pytest.approx(0.01 + obj['size'][2] / 2, abs=1e-6)
        # La caja tiene el mismo grosor perpendicular al plano en ambas orientaciones.
        size = [float(v) for v in model.findtext('link/collision/geometry/box/size').split()]
        tilt = pitch - theta
        thickness = abs(math.sin(tilt)) * size[0] + abs(math.cos(tilt)) * size[2]
        assert thickness == pytest.approx(obj['size'][2])
        assert model.findtext('link/collision/surface/friction/bullet/friction') == '0.5'


def _positions(accel, angle_deg, dt=0.2):
    theta = math.radians(angle_deg)
    out = []
    for t in (0.2, 0.4, 0.6):
        s = accel * t * t / 2
        out.append((s * math.cos(theta), 0.0, -s * math.sin(theta)))
    return out


def test_measure_recovers_friction():
    theta = math.radians(30)
    accel = G * (math.sin(theta) - 0.25 * math.cos(theta))
    result = measure(_positions(accel, 30), 30, 0.2)
    assert result['estado'] == 'desliza'
    assert result['mu_efectiva'] == pytest.approx(0.25)
    assert measure(_positions(0.0, 10), 10, 0.2)['estado'] == 'quieto'


def test_rule_fit_prefers_matching_rule():
    results = []
    for case in cases():
        theta = math.radians(case['angle_deg'])
        mu = min(case['mu_object'], case['mu_plane'])
        slides = math.tan(theta) > mu
        results.append({**case, 'estado': 'desliza' if slides else 'quieto',
                        'mu_efectiva': mu if slides else None})
    fit = rule_fit(results)
    assert fit['mínimo'] == (len(results), 0.0)
    assert fit['producto'][0] < len(results)


def test_bullet_rule_depends_on_orientation():
    rule = RULES['anisótropa de bullet']
    assert rule(0.8, 0.5, 'normal') == pytest.approx(0.16)
    assert rule(0.8, 0.5, 'girado') == pytest.approx(0.2)


def test_parse_pose_info_fills_omitted_zeros():
    text = """header {
}
pose {
  name: "caso_00"
  id: 8
  position {
    x: -0.5
    z: 4.9e-05
  }
  orientation {
    y: 0.34
    w: 0.93
  }
}
pose {
  name: "plano_caso_00"
  id: 4
  position {
  }
  orientation {
    w: 1
  }
}
"""
    poses = parse_pose_info(text)
    assert poses['caso_00'] == pytest.approx((-0.5, 0.0, 4.9e-05))
    assert poses['plano_caso_00'] == (0.0, 0.0, 0.0)
