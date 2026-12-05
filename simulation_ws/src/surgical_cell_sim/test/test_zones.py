import os
import xml.etree.ElementTree as ET

import pytest
import yaml

from surgical_cell_sim.cell import load_cell, zone_boxes
from surgical_cell_sim.rviz import ZONES_TOPIC, add_zone_display
from surgical_cell_sim.world import build_world_sdf

CELL = os.path.join(os.path.dirname(__file__), '..', 'config', 'cell.yaml')


def test_zones_are_on_the_table_and_do_not_overlap():
    cell = load_cell(CELL)
    boxes = {name: (size, center) for name, _, size, center in zone_boxes(cell)}
    size, center = boxes['zona_instrumental']
    assert size[:2] == pytest.approx((0.30, 0.34))
    assert center[:2] == pytest.approx((0.215, 0.0))
    top = cell['table']['top_z']
    for size, center in boxes.values():
        assert center[2] - size[2] / 2 == pytest.approx(top)     # apoyada sobre la mesa
    delivery_size, delivery_center = boxes['zona_entrega']
    assert delivery_center[1] - delivery_size[1] / 2 > boxes['zona_instrumental'][0][1] / 2


def test_zones_in_gazebo_are_only_visual():
    cell = load_cell(CELL)
    world = ET.fromstring(build_world_sdf(cell)).find('world')
    for name, _, size, center in zone_boxes(cell):
        model = world.find(f"model[@name='{name}']")
        assert model.findtext('static') == 'true'
        assert model.find('link/collision') is None
        assert [float(v) for v in model.findtext('pose').split()[:3]] == pytest.approx(center)
        text = model.find('link/visual/geometry/box/size').text
        assert [float(v) for v in text.split()] == pytest.approx(size)


def test_rviz_display_is_added_without_losing_the_rest():
    base = {'Visualization Manager': {'Displays': [{'Class': 'x'}]}}
    out = yaml.safe_load(add_zone_display(yaml.safe_dump(base)))['Visualization Manager']['Displays']
    assert out[0] == {'Class': 'x'} and out[1]['Topic']['Value'] == ZONES_TOPIC


def test_rejects_inverted_zone():
    cell = load_cell(CELL)
    cell['zones']['zona_entrega']['x'] = [0.2, 0.1]
    with pytest.raises(ValueError):
        zone_boxes(cell)
