import os
import xml.etree.ElementTree as ET

import pytest

from surgical_cell_sim.cell import load_cell, table_box
from surgical_cell_sim.world import build_world_sdf

CELL = os.path.join(os.path.dirname(__file__), '..', 'config', 'cell.yaml')


def test_world_matches_cell():
    cell = load_cell(CELL)
    world = ET.fromstring(build_world_sdf(cell)).find('world')
    assert [float(v) for v in world.findtext('gravity').split()] == [0.0, 0.0, -9.81]

    size, center = table_box(cell['table'])
    model = world.find(f"model[@name='{cell['table']['id']}']")
    assert model.findtext('static') == 'true'
    assert [float(v) for v in model.findtext('pose').split()[:3]] == pytest.approx(center)
    for tag in ('collision', 'visual'):
        text = model.find(f'link/{tag}/geometry/box/size').text
        assert [float(v) for v in text.split()] == pytest.approx(size)
