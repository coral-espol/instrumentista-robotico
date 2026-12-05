import math
import os
import xml.etree.ElementTree as ET

import pytest

from surgical_cell_sim.cell import load_cell
from surgical_cell_sim.grasp_object import (box_inertia, build_object_sdf, evaluate_rest,
                                            load_object, parse_gz_model_pose, rest_pose)
from surgical_cell_sim.world import build_world_sdf

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
CELL = os.path.join(CONFIG, 'cell.yaml')
OBJECT = os.path.join(CONFIG, 'grasp_object.yaml')


def test_box_inertia():
    assert box_inertia(12.0, [1.0, 2.0, 3.0]) == pytest.approx((13.0, 10.0, 5.0))


def test_object_rests_on_table_inside_zone():
    cell, obj = load_cell(CELL), load_object(OBJECT)
    x, y, z, _ = rest_pose(obj, cell)
    zone = cell['zones'][obj['zone']]
    assert zone['x'][0] < x < zone['x'][1] and zone['y'][0] < y < zone['y'][1]
    assert z - obj['size'][2] / 2 == pytest.approx(cell['table']['top_z'])


def test_object_outside_zone_is_rejected():
    cell, obj = load_cell(CELL), load_object(OBJECT)
    obj['yaw_deg'] = 0.0
    obj['offset'] = [0.10, 0.0]     # largo a lo largo de x: 0.10 + 0.075 > 0.15
    with pytest.raises(ValueError):
        rest_pose(obj, cell)
    obj['zone'] = 'no_existe'
    with pytest.raises(ValueError):
        rest_pose(obj, cell)


@pytest.mark.parametrize('field, value', [('mass', 0.0), ('size', [0.1, 0.0, 0.1]),
                                          ('friction', -0.1)])
def test_invalid_object_is_rejected(tmp_path, field, value):
    obj = load_object(OBJECT)
    obj[field] = value
    path = tmp_path / 'objeto.yaml'
    path.write_text(f'object: {obj}\n', encoding='utf-8')
    with pytest.raises(ValueError):
        load_object(str(path))


def test_object_sdf_in_world():
    cell, obj = load_cell(CELL), load_object(OBJECT)
    assert obj['name'] not in build_world_sdf(cell)     # desactivado por defecto
    world = ET.fromstring(build_world_sdf(cell, build_object_sdf(obj, cell))).find('world')
    model = world.find(f"model[@name='{obj['name']}']")
    assert model.find('static') is None                 # es dinámico
    link = model.find('link')
    assert float(link.findtext('inertial/mass')) == pytest.approx(obj['mass'])
    assert float(link.findtext('collision/surface/friction/ode/mu')) == obj['friction']
    assert (link.findtext('collision/geometry/box/size')
            == link.findtext('visual/geometry/box/size'))


def test_parse_gz_model_pose():
    text = """Model: [14]
  - Name: objeto_prueba
  - Pose [ XYZ (m) ] [ RPY (rad) ]:
    [0.215000 0.000000 0.002999]
    [0.000000 -0.000000 1.570800]
"""
    xyz, rpy = parse_gz_model_pose(text)
    assert xyz == pytest.approx((0.215, 0.0, 0.002999))
    assert rpy[2] == pytest.approx(1.5708)
    with pytest.raises(ValueError):
        parse_gz_model_pose('Service call timed out')


def test_evaluate_rest():
    expected = (0.2, 0.0, 0.003, 0.0)
    still = ((0.2, 0.0, 0.003), (0.0, 0.0, 0.0))
    assert evaluate_rest([still, still], expected)['estable']
    sliding = ((0.201, 0.0, 0.003), (0.0, 0.0, 0.0))
    assert not evaluate_rest([still, sliding], expected)['estable']
    tilted = ((0.2, 0.0, 0.003), (math.radians(5), 0.0, 0.0))
    assert not evaluate_rest([tilted, tilted], expected)['estable']
    sunk = ((0.2, 0.0, -0.010), (0.0, 0.0, 0.0))
    assert not evaluate_rest([sunk, sunk], expected)['estable']
