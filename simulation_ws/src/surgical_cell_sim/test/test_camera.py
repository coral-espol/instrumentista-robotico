import copy
import math
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

from surgical_cell_sim.camera import (bridge_config, camera_sdf, look_at_rpy, load_cameras,
                                      marker_cells, matmul, optical_rotation, pole_sdf, project,
                                      quaternion, rotation, sees, sensors_plugin, tf_chain,
                                      world_models, write_marker_textures)
from surgical_cell_sim.cell import load_cell, zone_boxes
from surgical_cell_sim.world import build_world_sdf

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
CAMERA = os.path.join(CONFIG, 'camera.yaml')
CELL = os.path.join(CONFIG, 'cell.yaml')


def raw():
    with open(CAMERA, encoding='utf-8') as f:
        return yaml.safe_load(f)


def load_from(tmp_path, data):
    path = tmp_path / 'camera.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    return load_cameras(str(path))


def quat_matrix(q):
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def by_name(config):
    return {c['name']: c for c in config['cameras']}


def test_default_poses_match_the_bench_document():
    cams = by_name(load_cameras(CAMERA))
    assert cams['cam1']['rpy'] == pytest.approx((0.0, 0.8240, 2.1353), abs=5e-4)
    assert cams['cam2']['rpy'] == pytest.approx((0.0, 0.9551, -1.9420), abs=5e-4)
    # Cuaterniones del documento (x, y, z, w) en base_link.
    assert quaternion(cams['cam1']['rpy']) == pytest.approx((-0.3508, 0.1931, 0.8028, 0.4418), abs=1e-3)
    assert quaternion(cams['cam2']['rpy']) == pytest.approx((0.3794, 0.2594, -0.7331, 0.5013), abs=1e-3)


def test_cameras_look_at_the_target_and_see_the_workspace():
    config = load_cameras(CAMERA)
    cell = load_cell(CELL)
    for camera in config['cameras']:
        s = camera['sensor']
        u, v, z = project(camera, (0.140, 0.179, 0.140))
        assert (u, v) == pytest.approx((s['cx'], s['cy']), abs=0.5)    # el punto de mira cae en el punto principal
        assert 0.9 < z < 1.5
        for name, zone, size, center in zone_boxes(cell):
            for dx in (-1, 1):
                for dy in (-1, 1):
                    corner = (center[0] + dx * size[0] / 2, center[1] + dy * size[1] / 2, 0.0)
                    assert sees(camera, corner), (camera['name'], name, corner)
        for item in config['markers']['items']:
            assert sees(camera, (*item['xy'], 0.0), margin_px=30), (camera['name'], item)


def test_point_behind_the_camera_is_rejected():
    camera = load_cameras(CAMERA)['cameras'][0]
    with pytest.raises(ValueError):
        project(camera, (3.0, -3.0, 2.0))
    assert not sees(camera, (3.0, -3.0, 2.0))


def test_look_at_and_rpy_are_equivalent():
    rpy = look_at_rpy((1.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    assert rpy == pytest.approx((0.0, math.pi / 4, math.pi))
    with pytest.raises(ValueError):
        look_at_rpy((0.1, 0.2, 0.3), (0.1, 0.2, 0.3))


def test_optical_frame_chain_matches_the_direct_rotation():
    config = load_cameras(CAMERA)
    for camera in config['cameras']:
        link, optical = tf_chain(config, camera)
        assert (link['parent'], link['child']) == ('link_base', f"{camera['name']}_link")
        assert (optical['parent'], optical['child']) == (link['child'], camera['optical_frame'])
        # El eje z óptico (adelante) debe coincidir con el eje x del camera_link.
        z_optical = [optical_rotation(camera)[i][2] for i in range(3)]
        x_link = [rotation(camera['rpy'])[i][0] for i in range(3)]
        assert z_optical == pytest.approx(x_link)
        # y óptico (abajo) = -z del camera_link
        y_optical = [optical_rotation(camera)[i][1] for i in range(3)]
        assert y_optical == pytest.approx([-rotation(camera['rpy'])[i][2] for i in range(3)])
        # La composición de las dos TF publicadas da la misma rotación.
        composed = matmul(quat_matrix(link['quat']), quat_matrix(optical['quat']))
        for row_a, row_b in zip(composed, optical_rotation(camera)):
            assert row_a == pytest.approx(row_b, abs=1e-9)


def test_camera_sdf_declares_calibrated_intrinsics_and_no_distortion():
    camera = load_cameras(CAMERA)['cameras'][0]
    model = ET.fromstring(f'<root>{camera_sdf(camera)}</root>').find('model')
    sensor = model.find('link/sensor')
    assert sensor.get('type') == 'camera'
    assert sensor.findtext('gz_frame_id') == 'cam1_optical_frame'
    assert sensor.findtext('topic') == 'cam1/image_raw'
    assert float(sensor.findtext('update_rate')) == pytest.approx(camera['sensor']['rate_hz'])
    cam = sensor.find('camera')
    assert float(cam.findtext('horizontal_fov')) == pytest.approx(1.0253, abs=1e-4)
    assert float(cam.findtext('lens/intrinsics/cy')) == pytest.approx(486.2061283092063)
    assert float(cam.findtext('lens/projection/p_cx')) == pytest.approx(962.6767493964529)
    assert cam.find('distortion') is None
    assert (int(cam.findtext('image/width')), int(cam.findtext('image/height'))) == (1920, 1080)
    assert model.find('static').text == 'true'


def test_pole_goes_from_the_table_to_the_camera():
    camera = load_cameras(CAMERA)['cameras'][0]
    model = ET.fromstring(f'<root>{pole_sdf(camera, -0.001)}</root>').find('model')
    assert float(model.findtext('link/visual/geometry/cylinder/length')) == pytest.approx(1.201)
    assert model.find('link/collision') is None             # solo visual
    bare = dict(camera, pole=None)
    assert pole_sdf(bare, -0.001) == ''
    with pytest.raises(ValueError):
        pole_sdf(dict(camera, xyz=(0.0, 0.0, -0.5)), -0.001)


def test_bridge_config_has_image_and_info_for_each_camera():
    config = load_cameras(CAMERA)
    entries = yaml.safe_load(bridge_config(config))
    assert len(entries) == 2 * len(config['cameras'])
    by_ros = {e['ros_topic_name']: e for e in entries}
    assert by_ros['/cam1/image_raw']['gz_topic_name'] == 'cam1/image_raw'
    assert by_ros['/cam1/image_raw']['ros_type_name'] == 'sensor_msgs/msg/Image'
    assert by_ros['/cam2/camera_info']['gz_topic_name'] == 'cam2/camera_info'
    assert by_ros['/cam2/camera_info']['gz_type_name'] == 'gz.msgs.CameraInfo'
    assert {e['direction'] for e in entries} == {'GZ_TO_ROS'}


def test_world_without_cameras_is_unchanged_and_with_cameras_has_the_sensor_system():
    cell = load_cell(CELL)
    plain = build_world_sdf(cell)
    assert 'sensors-system' not in plain and 'cam1' not in plain
    config = load_cameras(CAMERA)
    sdf = build_world_sdf(cell, world_models(config, cell['table']['top_z']), sensors_plugin('ogre2'))
    world = ET.fromstring(sdf).find('world')
    plugin = [p for p in world.findall('plugin') if p.get('filename') == 'gz-sim-sensors-system']
    assert len(plugin) == 1 and plugin[0].findtext('render_engine') == 'ogre2'
    assert {m.get('name') for m in world.findall('model')} >= {'cam1', 'cam2', 'cam1_poste', 'cam2_poste'}


def test_marker_dictionary_cells():
    assert marker_cells('DICT_4X4_50') == 6
    assert marker_cells('DICT_6X6_250') == 8
    with pytest.raises(ValueError):
        marker_cells('DICT_APRILTAG_36h11')


def test_marker_textures_and_models(tmp_path):
    cv2 = pytest.importorskip('cv2')
    if not hasattr(cv2, 'aruco'):
        pytest.skip('cv2.aruco no disponible')
    config = load_cameras(CAMERA)
    textures = write_marker_textures(config['markers'], str(tmp_path))
    assert sorted(textures) == [0, 1, 2, 3]
    image = cv2.imread(textures[0], cv2.IMREAD_GRAYSCALE)
    assert image.shape == (8 * 32, 8 * 32)
    assert image[0, 0] == 255                                # margen blanco
    cell = load_cell(CELL)
    world = ET.fromstring('<root>' + world_models(config, cell['table']['top_z'], textures) + '</root>')
    marker = world.find("model[@name='marcador_2']")
    assert marker.findtext('link/visual/material/pbr/metal/albedo_map') == textures[2]
    side = float(marker.findtext('link/visual/geometry/plane/size').split()[0])
    assert side == pytest.approx(0.06 * 8 / 6)               # cuadro negro de 6 cm + margen de una celda


@pytest.mark.parametrize('mutate, message', [
    (lambda d: d['cameras']['cam1'].update(rpy=[0, 0, 0]), 'exactamente una'),
    (lambda d: d['cameras']['cam1'].pop('look_at'), 'exactamente una'),
    (lambda d: d['cameras'].update({'Cam 3': d['cameras']['cam1']}), 'nombre de cámara'),
    (lambda d: d['cameras']['cam2'].update(image_topic='/cam1/image_raw'), 'repetido'),
    (lambda d: d['cameras']['cam2'].update(image_topic='cam2/image_raw'), 'sin "/"'),
    (lambda d: d['sensor'].update(cx=5000.0), 'punto principal'),
    (lambda d: d['sensor'].update(near=5.0), 'near'),
    (lambda d: d['sensor'].update(rate_hz=0), 'rate_hz'),
    (lambda d: d['cameras']['cam1'].update(xyz=[1, 2]), 'xyz'),
    (lambda d: d.update(cameras={}), 'ninguna cámara'),
])
def test_invalid_configurations_are_rejected(tmp_path, mutate, message):
    data = copy.deepcopy(raw())
    mutate(data)
    with pytest.raises(ValueError, match=message):
        load_from(tmp_path, data)


def test_camera_overrides_sensor_values(tmp_path):
    data = copy.deepcopy(raw())
    data['cameras']['cam2']['rate_hz'] = 30.0
    cams = by_name(load_from(tmp_path, data))
    assert cams['cam2']['sensor']['rate_hz'] == 30.0
    assert cams['cam1']['sensor']['rate_hz'] == 5.0


def test_matrix_quaternion_round_trip():
    from surgical_cell_sim.camera import matrix_quaternion
    for rpy in [(0, 0, 0), (0.1, 0.2, 0.3), (0, 0.824, 2.1353), (3.0, -1.2, 0.4), (-1.5708, 0, -1.5708)]:
        q = matrix_quaternion(rotation(rpy))
        assert q == pytest.approx(quaternion(rpy), abs=1e-9) or q == pytest.approx(
            tuple(-v for v in quaternion(rpy)), abs=1e-9)
