import math
import os

import pytest

from surgical_cell_sim.grasp_tests import (drift, evaluate_contact, evaluate_hold, evaluate_lift,
                                           evaluate_release, evaluate_transport, load_criteria,
                                           pending_text, relative_pose)

CRITERIA_FILE = os.path.join(os.path.dirname(__file__), '..', 'config', 'grasp_criteria.yaml')
C = load_criteria(CRITERIA_FILE)
ZONE = {'x': [0.0, 0.2], 'y': [0.2, 0.4]}


def pair(t, flange_xyz, offset=(0.0, 0.0, -0.1), flange_yaw=0.0, object_yaw=None):
    """Objeto fijo respecto a la brida (desplazado `offset` en el marco de la brida)."""
    c, s = math.cos(flange_yaw), math.sin(flange_yaw)
    obj = (flange_xyz[0] + c * offset[0] - s * offset[1], flange_xyz[1] + s * offset[0] + c * offset[1],
           flange_xyz[2] + offset[2])
    return ((t, obj, (0, 0, flange_yaw if object_yaw is None else object_yaw)),
            (t, flange_xyz, (0, 0, flange_yaw)))


def series(fn, n=40, dt=0.1):
    return [fn(i * dt) for i in range(n)]


def test_criteria_file_is_valid(tmp_path):
    assert C['hold_s'] > 0 and C['lift_height_m'] > 0
    bad = tmp_path / 'c.yaml'
    bad.write_text('criteria: {hold_s: -1}', encoding='utf-8')
    with pytest.raises(ValueError):
        load_criteria(str(bad))


def test_relative_pose_follows_flange_rotation():
    o, f = pair(0.0, (0.2, 0.0, 0.3), flange_yaw=math.radians(90))
    m = relative_pose(o, f)
    assert [m[i][3] for i in range(3)] == pytest.approx([0.0, 0.0, -0.1], abs=1e-9)
    moves, turns = drift(series(lambda t: pair(t, (0.2, 0.0, 0.3), flange_yaw=t)))
    assert moves < 1e-9 and turns < 1e-6


def test_contact_requires_blocked_closing():
    blocked = [(i * 0.1, 0.01 - min(i, 5) * 0.001) for i in range(15)]      # se detiene en 0.005
    assert evaluate_contact(blocked, 0.0, 0.002, C)['ok']
    empty = [(i * 0.1, max(0.0, 0.01 - i * 0.002)) for i in range(15)]      # llega a 0
    assert not evaluate_contact(empty, 0.0, 0.002, C)['ok']
    moving = [(i * 0.1, 0.02 - i * 0.001) for i in range(10)]               # aún en movimiento
    assert not evaluate_contact(moving, 0.0, 0.002, C)['ok']
    with pytest.raises(ValueError):
        evaluate_contact(blocked[:2], 0.0, 0.002, C)


def test_hold_passes_and_detects_slip_rotation_and_drop():
    steady = series(lambda t: pair(t, (0.2, 0.0, 0.1)))
    assert evaluate_hold(steady, C)['ok']
    short = steady[:10]
    assert not evaluate_hold(short, C)['ok']                                 # menos de hold_s
    slip = series(lambda t: pair(t, (0.2, 0.0, 0.1), offset=(0.0, 0.0005 * t * 10, -0.1)))
    assert not evaluate_hold(slip, C)['ok']
    turned = series(lambda t: pair(t, (0.2, 0.0, 0.1), object_yaw=math.radians(10) * t / 4))
    assert not evaluate_hold(turned, C)['ok']
    dropping = series(lambda t: pair(t, (0.2, 0.0, 0.1), offset=(0.0, 0.0, -0.1 - 0.0005 * t * 10)))
    result = evaluate_hold(dropping, C)
    assert not result['ok'] and result['caida_m'] > C['max_drop_m']


def test_lift_needs_height_without_slip():
    rising = series(lambda t: pair(t, (0.2, 0.0, 0.1 + 0.02 * t)))           # sube 7.8 cm en 3.9 s
    assert evaluate_lift(rising, C)['ok']
    low = series(lambda t: pair(t, (0.2, 0.0, 0.1 + 0.005 * t)))
    assert not evaluate_lift(low, C)['ok']
    assert evaluate_lift(low, C)['elevacion_m'] < C['lift_height_m']
    slipping = series(lambda t: ((t, (0.2, 0.0, 0.0), (0, 0, 0)), (t, (0.2, 0.0, 0.1 + 0.02 * t), (0, 0, 0))))
    assert not evaluate_lift(slipping, C)['ok']                              # el objeto no sube con la brida


def test_transport_must_end_inside_zone():
    inside = series(lambda t: pair(t, (0.1 * (1 - t / 4), 0.3, 0.3)))
    assert evaluate_transport(inside, ZONE, C)['ok']
    outside = series(lambda t: pair(t, (0.1, 0.1, 0.3)))
    result = evaluate_transport(outside, ZONE, C)
    assert not result['ok'] and not result['dentro_de_zona']
    strict = dict(C, zone_margin_m=0.1)
    assert not evaluate_transport(inside, ZONE, strict)['ok']                # el borde exige margen


def test_release_rests_and_does_not_follow():
    def released(t):                                                         # la brida se aleja 5 cm; el objeto queda
        flange = (0.2, 0.0, 0.1 + 0.05 * min(t, 1.0))
        return ((t, (0.2, 0.0, 0.0), (0, 0, 0)), (t, flange, (0, 0, 0)))
    assert evaluate_release(series(released, n=40), C)['ok']
    follows = series(lambda t: pair(t, (0.2, 0.0, 0.1 + 0.05 * min(t, 1.0))), n=40)
    result = evaluate_release(follows, C)
    assert not result['ok'] and result['siguio_a_la_brida']
    rolling = series(lambda t: ((t, (0.2 + 0.01 * t, 0.0, 0.0), (0, 0, 0)), (t, (0.2, 0.0, 0.2), (0, 0, 0))))
    assert not evaluate_release(rolling, C)['ok']                            # sigue moviéndose
    assert not evaluate_release(series(released, n=10), C)['ok']             # no hay tiempo de reposo


def test_pending_text_mentions_thresholds():
    for number in range(5, 10):
        assert pending_text(number, C)
    assert '3 s' in pending_text(6, C) and '5 cm' in pending_text(7, C)


def test_battery_report_markdown():
    pytest.importorskip('rclpy')    # gripper_tests importa rclpy
    from surgical_cell_sim.gripper_tests import FAIL, PASS, PENDING, markdown
    rows = [(1, 'carga', PASS, 'ok'), (2, 'montaje', FAIL, 'mal'), (5, 'contacto', PENDING, 'criterio')]
    cfg = {'base_link': 'b', 'parent_link': 'link_eef', 'control': {'joint': 'j', 'type': 'trajectory'}}
    text = markdown(rows, cfg)
    assert '| 2 | montaje | FALLA | mal |' in text
    assert 'Ejecutadas con resultado favorable: 1/9. Fallas: 1. Pendientes: 1.' in text
