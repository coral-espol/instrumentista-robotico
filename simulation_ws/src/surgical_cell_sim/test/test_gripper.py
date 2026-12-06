import os
import xml.etree.ElementTree as ET

import pytest

from surgical_cell_sim.gripper import (build_wrapper_srdf, build_wrapper_xacro, collision_pairs,
                                       load_gripper, resource_paths)
from surgical_cell_sim.gripper_check import (FAIL, INFO, PASS, URDF_MAPPINGS, WARN,
                                             check_description, expand)

HERE = os.path.dirname(__file__)
FIXTURE = os.path.join(HERE, 'fixtures', 'pieza_prueba.xacro')
CONFIG = os.path.join(HERE, '..', 'config', 'gripper.yaml')

VENDOR = """<robot name="r">
  <link name="link6"/><link name="link_eef"/>
  <joint name="joint6" type="revolute"><parent link="link6"/><child link="link_eef"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
</robot>"""
INERTIAL = '<inertial><mass value="0.1"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-5"/></inertial>'
BOX = '<geometry><box size="0.01 0.01 0.01"/></geometry>'


def gripper(extra='', base_joint='fixed', base_parent='link_eef', inertial=INERTIAL,
            collision=f'<collision>{BOX}</collision>'):
    return VENDOR.replace('</robot>', f"""
  <link name="g_base">{inertial}<visual>{BOX}</visual>{collision}</link>
  <joint name="g_mount" type="{base_joint}"><parent link="{base_parent}"/><child link="g_base"/>
    <origin xyz="0 0 0.01" rpy="0 0 0"/></joint>
  <link name="g_tcp"/>
  <joint name="g_tcp_j" type="fixed"><parent link="g_base"/><child link="g_tcp"/>
    <origin xyz="0 0 0.10"/></joint>
  {extra}
</robot>""")


CFG = {'base_link': 'g_base', 'parent_link': 'link_eef', 'tcp_frame': 'g_tcp'}


def status(results, name):
    return next(s for s, n, _ in results if n.startswith(name))


def test_valid_gripper_passes_all_checks():
    results = check_description(gripper(), VENDOR, CFG)
    assert not [r for r in results if r[0] in (FAIL, WARN)], results
    assert status(results, 'distancia link_eef') == PASS     # 0.01 + 0.10 = 11 cm


def test_distance_outside_preferred_range_warns():
    cfg = {**CFG, 'tcp_frame': 'g_base'}
    assert status(check_description(gripper(), VENDOR, cfg), 'distancia link_eef') == WARN


def test_wrong_parent_or_joint_type_fails():
    assert status(check_description(gripper(base_parent='link6'), VENDOR, CFG), 'base fija') == FAIL
    assert status(check_description(gripper(base_joint='revolute'), VENDOR, CFG), 'base fija') == FAIL


def test_missing_base_link_fails():
    cfg = {**CFG, 'base_link': 'no_existe'}
    assert check_description(gripper(), VENDOR, cfg)[-1][0] == FAIL


@pytest.mark.parametrize('inertial', ['', '<inertial><mass value="0"/><inertia ixx="1" iyy="1" izz="1"/></inertial>',
                                      '<inertial><mass value="0.1"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-2"/></inertial>'])
def test_invalid_mass_or_inertia_fails(inertial):
    assert status(check_description(gripper(inertial=inertial), VENDOR, CFG), 'masa e inercia') == FAIL


def test_missing_collision_warns():
    results = check_description(gripper(collision=''), VENDOR, CFG)
    assert status(results, 'colisión') == WARN


def test_missing_mesh_fails():
    mesh = '<link name="g_dedo">' + INERTIAL + '<visual><geometry><mesh filename="file:///no/existe.stl"/></geometry></visual><collision>' + BOX + '</collision></link>'
    extra = mesh + '<joint name="g_dedo_j" type="fixed"><parent link="g_base"/><child link="g_dedo"/></joint>'
    assert status(check_description(gripper(extra), VENDOR, CFG), 'archivos de malla') == FAIL


def test_joint_checks():
    def with_joint(joint):
        extra = (f'<link name="g_dedo">{INERTIAL}<visual>{BOX}</visual><collision>{BOX}</collision></link>'
                 f'<joint name="g_dedo_j" type="prismatic"><parent link="g_base"/><child link="g_dedo"/>'
                 f'{joint}</joint>')
        return check_description(gripper(extra), VENDOR, CFG)
    good = with_joint('<limit lower="0" upper="0.02" effort="5" velocity="0.1"/>')
    assert status(good, 'articulaciones del gripper') == PASS
    assert ('INFO', 'articulaciones actuadas / mimic', 'g_dedo_j / ninguna') in good
    assert status(with_joint('<limit lower="0.02" upper="0.01" effort="5" velocity="0.1"/>'),
                  'articulaciones del gripper') == FAIL
    assert status(with_joint('<limit lower="0" upper="0.02" effort="5" velocity="0.1"/>'
                             '<mimic joint="no_existe"/>'), 'articulaciones del gripper') == FAIL


def test_two_actuated_joints_warn():
    def finger(n):
        return (f'<link name="d{n}">{INERTIAL}<visual>{BOX}</visual><collision>{BOX}</collision></link>'
                f'<joint name="j{n}" type="prismatic"><parent link="g_base"/><child link="d{n}"/>'
                '<limit lower="0" upper="0.02" effort="5" velocity="0.1"/></joint>')
    assert status(check_description(gripper(finger(1) + finger(2)), VENDOR, CFG),
                  'un solo grado') == WARN


def test_modified_vendor_robot_fails():
    modified = gripper().replace('xyz="0 0 0.1"', 'xyz="0 0 0.2"')
    assert status(check_description(modified, VENDOR, CFG), 'robot oficial') == FAIL


def test_heavy_gripper_warns():
    heavy = '<inertial><mass value="0.5"/><inertia ixx="1e-3" iyy="1e-3" izz="1e-3"/></inertial>'
    assert status(check_description(gripper(inertial=heavy), VENDOR, CFG), 'masa total') == WARN


def test_empty_config_is_rejected_with_clear_message():
    with pytest.raises(ValueError, match='falta: xacro_file, macro, base_link'):
        load_gripper(CONFIG)


def test_config_validation(tmp_path):
    def write(text):
        path = tmp_path / 'g.yaml'
        path.write_text(text, encoding='utf-8')
        return str(path)
    ok = "gripper: {xacro_file: /x.xacro, macro: m, base_link: b, macro_params: {parent: link_eef}}"
    cfg = load_gripper(write(ok))
    assert cfg['parent_link'] == 'link_eef' and cfg['ignore_collisions'] == []
    with pytest.raises(ValueError):
        load_gripper(write(ok.replace('macro: m', 'macro: "m><x"')))
    with pytest.raises(ValueError):
        load_gripper(write(ok.replace('{parent', '{"p q"').replace('link_eef}}', 'link_eef}, ignore_collisions: [[a]]}')))


def test_wrapper_files():
    cfg = {'xacro_file': '/g.xacro', 'macro': 'mi_gripper', 'base_link': 'b', 'parent_link': 'link_eef',
           'macro_params': {'parent': 'link_eef', 'xyz': '0 0 0.01'}, 'ignore_collisions': [['b', 'dedo']]}
    xacro = ET.fromstring(build_wrapper_xacro(cfg))
    names = [child.tag.split('}')[1] for child in xacro]
    assert names == ['include', 'include', 'mi_gripper']
    assert xacro[2].attrib == {'parent': 'link_eef', 'xyz': '0 0 0.01'}
    assert [list(p) for p in [('b', 'link6'), ('b', 'link_eef'), ('b', 'dedo')]] == collision_pairs(cfg)
    srdf = ET.fromstring(build_wrapper_srdf(cfg))
    assert len(srdf.findall('disable_collisions')) == 3


def test_resource_paths_adds_ros_shares_once():
    env = {'AMENT_PREFIX_PATH': '/a:/b', 'GZ_SIM_RESOURCE_PATH': '/x:/a/share'}
    assert resource_paths(env) == '/x:/a/share:/b/share'


def test_fixture_expands_in_official_robot():
    pytest.importorskip('xacro')
    pytest.importorskip('ament_index_python')
    cfg = {'xacro_file': FIXTURE, 'macro': 'pieza_prueba', 'base_link': 'pieza_base',
           'parent_link': 'link_eef', 'tcp_frame': 'pieza_tcp', 'ignore_collisions': [],
           'macro_params': {'parent': 'link_eef'}}
    from tempfile import TemporaryDirectory
    with TemporaryDirectory() as tmp:
        path = os.path.join(tmp, 'w.urdf.xacro')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(build_wrapper_xacro(cfg))
        final = expand(path, URDF_MAPPINGS)
    names = [j.get('name') for j in ET.fromstring(final).findall('joint')]
    assert 'pieza_montaje' in names and 'joint6' in names
