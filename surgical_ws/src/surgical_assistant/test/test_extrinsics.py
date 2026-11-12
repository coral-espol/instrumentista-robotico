import math
import os

import cv2
import numpy as np
import pytest

from surgical_assistant import extrinsics as ex

CAMINFO = os.path.join(os.path.dirname(__file__), '..', 'config', 'mx_brio_1920x1080_camera_info.yaml')
SIZE = (1920, 1080)


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def quat_to_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


@pytest.fixture(scope='module')
def cam():
    return ex.load_camera_model(CAMINFO)


def truth(tilt_deg=3.0, yaw_deg=20.0, pos=(0.30, 0.05, 0.70)):
    """Cámara cenital: eje óptico hacia -z de la base, con una pequeña inclinación."""
    r_bc = rz(math.radians(yaw_deg)) @ rx(math.pi) @ rx(math.radians(tilt_deg)) @ ry(math.radians(tilt_deg / 2))
    return r_bc, np.array(pos, float)


def project(r_bc, t_bc, pts, k, dist):
    r_cb = r_bc.T
    rvec, _ = cv2.Rodrigues(r_cb)
    px, _ = cv2.projectPoints(pts.reshape(-1, 1, 3), rvec, (-r_cb @ t_bc).reshape(3, 1), k, dist)
    return px.reshape(-1, 2)


def grid(n=12, z=0.0, seed=0, span=(0.30, 0.20), center=(0.30, 0.05)):
    rng = np.random.default_rng(seed)
    xy = rng.uniform(-1, 1, (n, 2)) * np.array(span) + np.array(center)
    return np.column_stack([xy, np.full(n, z)])


def rot_err_deg(a, b):
    c = (np.trace(a.T @ b) - 1) / 2
    return math.degrees(math.acos(max(-1, min(1, c))))


def test_quat_roundtrip_and_rpy():
    for seed in range(20):
        rng = np.random.default_rng(seed)
        r = rz(rng.uniform(-3, 3)) @ ry(rng.uniform(-1.4, 1.4)) @ rx(rng.uniform(-3, 3))
        assert np.allclose(quat_to_matrix(ex.matrix_to_quat(r)), r, atol=1e-9)
        roll, pitch, yaw = ex.matrix_to_rpy(r)
        assert np.allclose(rz(yaw) @ ry(pitch) @ rx(roll), r, atol=1e-9)
    assert ex.matrix_to_quat(rx(math.pi))[3] >= 0.0


def test_load_camera_model_both_formats(cam, tmp_path):
    k, d, size = cam
    assert size == SIZE and k.shape == (3, 3) and d.size == 5
    y = tmp_path / 'p.yaml'
    y.write_text('resolucion: [1920, 1080]\nmatriz_camara:\n- [1000.0, 0.0, 960.0]\n- [0.0, 1000.0, 540.0]\n'
                 '- [0.0, 0.0, 1.0]\ncoeficientes_distorsion:\n- [0.1, 0.0, 0.0, 0.0, 0.0]\n')
    k2, d2, s2 = ex.load_camera_model(str(y))
    assert k2[0, 0] == 1000.0 and d2[0] == 0.1 and s2 == (1920, 1080)
    (tmp_path / 'bad.yaml').write_text('a: 1\n')
    with pytest.raises(ValueError):
        ex.load_camera_model(str(tmp_path / 'bad.yaml'))


def test_normalize_redistort_roundtrip(cam):
    k, d, _ = cam
    px = np.array([[100.0, 80.0], [962.0, 486.0], [1800.0, 1000.0], [300.0, 900.0]])
    assert np.allclose(ex.redistort(ex.to_normalized(px, k, d), k, d), px, atol=1e-3)


def test_planar_noise_free_recovers_pose(cam):
    k, d, _ = cam
    r, t = truth()
    pts = grid(10)
    res = ex.solve_extrinsics(project(r, t, pts, k, d), pts, k, d, SIZE)
    assert res.planar
    assert rot_err_deg(res.r_bc, r) < 0.01
    assert np.linalg.norm(res.t_bc - t) < 1e-4
    assert res.rms_px < 1e-3
    assert res.height_m == pytest.approx(0.70, abs=1e-3)
    assert res.tilt_deg == pytest.approx(math.degrees(math.acos(-r[2, 2])), abs=0.01)
    assert np.allclose(quat_to_matrix(res.quat_xyzw), res.r_bc, atol=1e-9)


def test_planar_with_noise_is_accurate_in_plane(cam):
    k, d, _ = cam
    r, t = truth(tilt_deg=2.0)
    errs = []
    for seed in range(20):
        rng = np.random.default_rng(100 + seed)
        pts = grid(12, seed=seed)
        px = project(r, t, pts, k, d) + rng.normal(0, 0.5, (12, 2))
        res = ex.solve_extrinsics(px, pts, k, d, SIZE)
        # error sobre el plano de trabajo en puntos de prueba nuevos
        test_pts = grid(40, seed=500 + seed)
        test_xn = ex.to_normalized(project(r, t, test_pts, k, d), k, d)
        errs.append(np.nanmean(ex._plane_errors_mm(res.r_bc, res.t_bc, test_xn, test_pts)))
    assert np.mean(errs) < 3.0          # mm, con ruido de 0.5 px y 12 marcadores a 70 cm
    assert max(errs) < 8.0


def test_leave_one_out_flags_outlier(cam):
    k, d, _ = cam
    r, t = truth()
    pts = grid(12, seed=3)
    px = project(r, t, pts, k, d)
    px[4] += [40.0, -30.0]              # marcador mal medido
    res = ex.solve_extrinsics(px, pts, k, d, SIZE)
    assert int(np.nanargmax(res.loo_err_mm)) == 4
    assert res.loo_err_mm[4] > 3 * np.nanmedian(res.loo_err_mm)


def test_non_planar_points(cam):
    k, d, _ = cam
    r, t = truth(tilt_deg=8.0)
    rng = np.random.default_rng(1)
    pts = grid(14, seed=2)
    pts[:, 2] = rng.uniform(0.0, 0.12, 14)
    res = ex.solve_extrinsics(project(r, t, pts, k, d), pts, k, d, SIZE)
    assert not res.planar
    assert np.linalg.norm(res.t_bc - t) < 1e-3 and rot_err_deg(res.r_bc, r) < 0.05


def test_input_validation(cam):
    k, d, _ = cam
    pts = grid(3)
    with pytest.raises(ValueError):
        ex.solve_extrinsics(np.zeros((3, 2)), pts, k, d)
    with pytest.raises(ValueError):
        ex.solve_extrinsics(np.zeros((4, 2)), grid(5), k, d)


def test_warnings_few_points_and_low_coverage(cam):
    k, d, _ = cam
    r, t = truth()
    pts = grid(6, seed=5, span=(0.03, 0.03))
    res = ex.solve_extrinsics(project(r, t, pts, k, d), pts, k, d, SIZE)
    text = ' '.join(res.warnings)
    assert 'Pocos puntos' in text and 'cubren solo' in text


def test_csv_loaders(tmp_path):
    p = tmp_path / 'c.csv'
    p.write_text('# comentario\nu,v,x,y,z\n100.5,200.5,0.1,0.2,0.0\n300,400,0.3,0.4,0.0\n')
    px, pts = ex.load_correspondences_csv(str(p))
    assert px.shape == (2, 2) and pts[1, 1] == 0.4
    m = tmp_path / 'm.csv'
    m.write_text('id,x,y,z\n0,0.1,0.2,0.0\n7,0.3,0.4,0.01\n')
    mk = ex.load_markers_csv(str(m))
    assert set(mk) == {0, 7} and mk[7][2] == 0.01
    (tmp_path / 'bad.csv').write_text('a,b\n1,2\n')
    with pytest.raises(ValueError):
        ex.load_correspondences_csv(str(tmp_path / 'bad.csv'))
    with pytest.raises(ValueError):
        ex.load_markers_csv(str(tmp_path / 'bad.csv'))


def test_aruco_center_is_exact_under_perspective_and_distortion(cam):
    """El centro por diagonales coincide con la proyección real del centro, con distorsión de lente."""
    k, d, _ = cam
    r, t = truth(tilt_deg=25.0)
    half = 0.025
    c = np.array([0.45, 0.20, 0.0])
    corners3 = c + np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
    corners_px = project(r, t, corners3, k, d)
    center_true = project(r, t, c[None], k, d)[0]
    naive = corners_px.mean(axis=0)
    got = ex.aruco_center_pixel(corners_px, k, d)
    assert np.linalg.norm(got - center_true) < 0.05
    assert np.linalg.norm(naive - center_true) > np.linalg.norm(got - center_true)


def _marker_image(mid, size_px=240, dict_name='DICT_4X4_50'):
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    return cv2.aruco.generateImageMarker(dic, mid, size_px)


def test_aruco_detection_and_full_pipeline(cam):
    """Imagen sintética con marcadores reales → detección → PnP → pose recuperada (cámara sin distorsión)."""
    k, _, _ = cam
    d0 = np.zeros(5)
    r, t = truth(tilt_deg=4.0)
    centers = {0: (0.15, -0.05), 1: (0.45, 0.0), 2: (0.15, 0.20), 3: (0.45, 0.20), 4: (0.30, 0.05), 5: (0.25, -0.07)}
    half = 0.03
    img = np.full((SIZE[1], SIZE[0], 3), 255, np.uint8)
    for mid, (cx, cy) in centers.items():
        m = _marker_image(mid)
        mpx = m.shape[0]
        src = np.array([[0, 0], [mpx, 0], [mpx, mpx], [0, mpx]], np.float32)
        # esquinas TL,TR,BR,BL del marcador en la base: x del marcador → +x base, y hacia abajo → -y base
        c3 = np.array([[cx - half, cy + half, 0], [cx + half, cy + half, 0],
                       [cx + half, cy - half, 0], [cx - half, cy - half, 0]])
        dst = project(r, t, c3, k, d0).astype(np.float32)
        warp = cv2.warpPerspective(cv2.cvtColor(m, cv2.COLOR_GRAY2BGR), cv2.getPerspectiveTransform(src, dst),
                                   SIZE, flags=cv2.INTER_LINEAR, borderValue=(255, 255, 255))
        mask = cv2.warpPerspective(np.full((mpx, mpx), 255, np.uint8), cv2.getPerspectiveTransform(src, dst), SIZE)
        img[mask > 0] = warp[mask > 0]
    markers = {mid: np.array([cx, cy, 0.0]) for mid, (cx, cy) in centers.items()}
    markers[99] = np.array([9.0, 9.0, 0.0])          # en el CSV pero no en la imagen
    px, pts, info = ex.aruco_correspondences([img], markers, k, d0)
    assert info['ids'] == [0, 1, 2, 3, 4, 5] and info['missing'] == [99] and info['unknown'] == []
    res = ex.solve_extrinsics(px, pts, k, d0, SIZE)
    assert np.linalg.norm(res.t_bc - t) < 0.01      # < 1 cm con marcadores de 6 cm
    assert rot_err_deg(res.r_bc, r) < 0.5


def test_aruco_unknown_dictionary_and_empty_image(cam):
    blank = np.full((200, 200, 3), 255, np.uint8)
    assert ex.aruco_detect(blank) == {}
    with pytest.raises(ValueError):
        ex.aruco_detect(blank, 'DICT_NOPE')
    assert ex.aruco_dict_cells('DICT_4X4_50') == 6 and ex.aruco_dict_cells('DICT_5X5_100') == 7


def test_result_dict_and_tf_command(cam):
    k, d, _ = cam
    r, t = truth()
    pts = grid(10)
    res = ex.solve_extrinsics(project(r, t, pts, k, d), pts, k, d, SIZE)
    dd = ex.result_to_dict(res, 'link_base', 'overhead_camera_optical_frame', 'x.yaml')
    import yaml
    assert yaml.safe_load(yaml.safe_dump(dd))['fit']['n_points'] == 10     # serializable (sin np.float64)
    cmd = ex.static_tf_command(dd)
    assert '--frame-id link_base' in cmd and '--child-frame-id overhead_camera_optical_frame' in cmd
    assert f"--x {dd['translation']['x']:.6f}" in cmd
    assert 'fit' in dd and dd['fit']['n_points'] == 10
    assert 'Puntos: 10' in ex.format_report(res)
