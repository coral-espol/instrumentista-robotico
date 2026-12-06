import os
import xml.etree.ElementTree as ET

import pytest
import yaml

from surgical_cell_sim.gripper import (action_name, add_moveit_controller, build_wrapper_srdf,
                                       build_wrapper_xacro, collision_pairs, control_enabled,
                                       controller_params, load_gripper, merge_controller_params,
                                       resource_paths)
from surgical_cell_sim.gripper_check import (FAIL, INFO, PASS, URDF_MAPPINGS, WARN,
                                             Description, check_description, expand,
                                             mimic_relations, recommended_gain)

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


# ---- control (etapa 5) ----
BENCH = os.path.join(HERE, 'fixtures', 'deslizadores_prueba.yaml')
FINGER = ('<link name="d">' + INERTIAL + '<visual>' + BOX + '</visual><collision>' + BOX + '</collision></link>'
          '<joint name="j" type="prismatic"><parent link="g_base"/><child link="d"/>'
          '<limit lower="0" upper="0.02" effort="5" velocity="0.1"/></joint>')


@pytest.fixture
def bench(tmp_path):
    text = open(BENCH, encoding='utf-8').read().replace('{fixtures}', os.path.join(HERE, 'fixtures'))
    path = tmp_path / 'bench.yaml'
    path.write_text(text, encoding='utf-8')
    return load_gripper(str(path))


def test_no_control_by_default():
    assert not control_enabled({})
    assert not control_enabled({'control': {'joint': ''}})


def test_control_defaults_and_validation(bench, tmp_path):
    assert control_enabled(bench) and bench['control']['type'] == 'trajectory'
    assert bench['control']['controller'] == 'gripper_controller'

    def load(**changes):
        cfg = {'xacro_file': '/x', 'macro': 'm', 'base_link': 'b', 'control': {'joint': 'j', **changes}}
        path = tmp_path / 'c.yaml'
        path.write_text(yaml.safe_dump({'gripper': cfg}), encoding='utf-8')
        return load_gripper(str(path))
    assert load()['control']['tolerance'] == 0.002
    for bad in ({'type': 'otro'}, {'tolerance': 0}, {'mimic_joints': ['j']}, {'joint': 'a b'},
                {'max_acceleration': 0}):
        with pytest.raises(ValueError):
            load(**bad)


def test_ros2_control_block_in_wrapper(bench):
    block = ET.fromstring(build_wrapper_xacro(bench)).find('ros2_control')
    assert block.find('hardware/plugin').text == '$(arg ros2_control_plugin)'
    joints = {j.get('name'): j for j in block.findall('joint')}
    assert [c.get('name') for c in joints['dz_a_j'].findall('command_interface')] == ['position']
    assert joints['dz_b_j'].find('command_interface') is None      # mimic: solo estado
    assert [s.get('name') for s in joints['dz_b_j'].findall('state_interface')] == ['position', 'velocity']
    bench['control']['add_ros2_control'] = False
    assert ET.fromstring(build_wrapper_xacro(bench)).find('ros2_control') is None


def test_controller_params_by_type(bench):
    trajectory = controller_params(bench)
    assert trajectory['type'] == 'joint_trajectory_controller/JointTrajectoryController'
    assert trajectory['params']['joints'] == ['dz_a_j']
    assert trajectory['params']['constraints']['dz_a_j']['goal'] == 0.002
    assert action_name(bench) == '/gripper_controller/follow_joint_trajectory'
    bench['control']['type'] = 'parallel_gripper'
    parallel = controller_params(bench)
    assert parallel['type'] == 'parallel_gripper_action_controller/GripperActionController'
    assert parallel['params']['joint'] == 'dz_a_j' and parallel['params']['allow_stalling'] is True
    assert action_name(bench) == '/gripper_controller/gripper_cmd'


def test_merge_controller_params_keeps_original(bench):
    vendor = {'controller_manager': {'ros__parameters': {'lite6_traj_controller': {'type': 't'}}},
              'lite6_traj_controller': {'ros__parameters': {'joints': ['joint1']}}}
    merged = merge_controller_params(vendor, bench)
    assert 'gripper_controller' not in vendor['controller_manager']['ros__parameters']
    assert merged['controller_manager']['ros__parameters']['lite6_traj_controller'] == {'type': 't'}
    assert merged['gripper_controller']['ros__parameters']['joints'] == ['dz_a_j']


def test_moveit_controller_entry(bench):
    config = {'moveit_simple_controller_manager': {'controller_names': ['arm'], 'arm': {'joints': ['joint1']}},
              'robot_description_planning': {'joint_limits': {'joint1': {'max_velocity': 1.0}}}}
    full = add_moveit_controller(config, bench)
    assert full['robot_description_planning']['joint_limits']['dz_a_j'] == {
        'has_acceleration_limits': True, 'max_acceleration': 1.0}
    assert 'dz_a_j' not in config['robot_description_planning']['joint_limits']
    result = full['moveit_simple_controller_manager']
    assert config['moveit_simple_controller_manager']['controller_names'] == ['arm']
    assert result['controller_names'] == ['arm', 'gripper_controller']
    assert result['gripper_controller'] == {'type': 'FollowJointTrajectory',
                                            'action_ns': 'follow_joint_trajectory', 'joints': ['dz_a_j']}
    bench['control']['type'] = 'parallel_gripper'
    entry = add_moveit_controller(config, bench)['moveit_simple_controller_manager']['gripper_controller']
    assert entry == {'type': 'ParallelGripperCommand', 'action_ns': 'gripper_cmd',
                     'joints': ['dz_a_j'], 'command_joint': 'dz_a_j'}


def test_bench_passes_control_checks_when_expanded(bench, tmp_path):
    pytest.importorskip('xacro')
    pytest.importorskip('ament_index_python')
    official = ('<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="r"><xacro:include '
                'filename="$(find xarm_description)/urdf/xarm_device.urdf.xacro"/></robot>')
    paths = {}
    for name, text in (('g', build_wrapper_xacro(bench)), ('v', official)):
        paths[name] = tmp_path / f'{name}.xacro'
        paths[name].write_text(text, encoding='utf-8')
    final, vendor = expand(str(paths['g']), URDF_MAPPINGS), expand(str(paths['v']), URDF_MAPPINGS)
    results = check_description(final, vendor, bench)
    assert not [r for r in results if r[0] in (FAIL, WARN)], results
    assert mimic_relations(Description(final), ['dz_b_j']) == {'dz_b_j': ('dz_a_j', -1.0, 0.0)}


def test_control_checks_detect_inconsistencies():
    urdf = gripper(FINGER)
    cfg = {**CFG, 'control': {'joint': 'otra', 'mimic_joints': [], 'open_position': 0.5, 'close_position': 0.0}}
    results = check_description(urdf, VENDOR, cfg)
    assert status(results, 'articulación actuada = control.joint') == FAIL
    assert status(results, 'ros2_control del gripper') == FAIL            # sin interfaz de comando
    good = {**cfg, 'control': {**cfg['control'], 'joint': 'j'}}
    results = check_description(urdf, VENDOR, good)
    assert status(results, 'articulación actuada') == PASS
    assert status(results, 'control.max_acceleration') == WARN
    assert status(results, 'control.open_position') == FAIL               # 0.5 fuera de [0, 0.02]
    assert status(results, 'control.close_position') == PASS


def test_srdf_gripper_group(bench):
    srdf = ET.fromstring(build_wrapper_srdf(bench))
    assert srdf.find("group[@name='gripper']/joint").get('name') == 'dz_a_j'
    states = {g.get('name'): float(g.find('joint').get('value')) for g in srdf.findall('group_state')}
    assert states == {'open': 0.01, 'close': 0.0}
    bench['control']['close_position'] = None
    assert [g.get('name') for g in ET.fromstring(build_wrapper_srdf(bench)).findall('group_state')] == ['open']
    assert ET.fromstring(build_wrapper_srdf({**bench, 'control': {'joint': ''}})).find("group[@name='gripper']") is None


def test_recommended_gain_and_check():
    # 1 cm de recorrido, 0,1 m/s y 1000 Hz: ganancia máxima 0,01, recomendada 0,005.
    assert recommended_gain(0.1, 0.01, 1000.0) == pytest.approx(0.005)
    urdf = gripper(FINGER.replace('upper="0.02"', 'upper="0.01"').replace('velocity="0.1"', 'velocity="0.1"'))
    base = {**CFG, 'control': {'joint': 'j', 'mimic_joints': [], 'type': 'parallel_gripper',
                               'open_position': 0.01, 'close_position': 0.0, 'max_acceleration': 1.0}}
    name = 'control.position_gain'
    assert status(check_description(urdf, VENDOR, base), name) == WARN             # 0,1 por defecto
    good = {**base, 'control': {**base['control'], 'position_gain': 0.005}}
    assert status(check_description(urdf, VENDOR, good), name) == PASS
    traj = {**base, 'control': {**base['control'], 'type': 'trajectory'}}
    assert not [r for r in check_description(urdf, VENDOR, traj) if r[1].startswith(name)]
