import pytest

from surgical_cell_sim.guard import controller_processes
from surgical_cell_sim.limits import apply_velocity_limits


def config():
    return {'robot_description_planning': {'joint_limits': {
        'joint1': {'max_velocity': 2.14}, 'joint4': {'max_velocity': 2.14}}}}


def test_limits_only_lower_selected_joints():
    original = config()
    joints = apply_velocity_limits(original, {'joint4': 1.0})['robot_description_planning']['joint_limits']
    assert joints['joint4']['max_velocity'] == 1.0
    assert joints['joint1']['max_velocity'] == 2.14
    assert original == config()                       # no modifica la entrada


def test_limits_reject_unknown_joint():
    with pytest.raises(KeyError):
        apply_velocity_limits(config(), {'joint9': 1.0})


def test_guard_detects_both_backends():
    lines = ['/opt/ros/jazzy/lib/controller_manager/ros2_control_node --ros-args',
             'ruby /opt/ros/jazzy/opt/gz_tools_vendor/bin/gz sim -s -r world.sdf',
             'gz sim server',
             "/bin/bash -c pgrep -af 'gz sim|ros2_control_node'",
             '/opt/ros/jazzy/lib/rviz2/rviz2']
    assert controller_processes(lines) == lines[:3]
