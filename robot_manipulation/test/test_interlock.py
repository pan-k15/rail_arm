"""Rail rule and tool geometry on the real URDF."""
import subprocess
from pathlib import Path

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory

from robot_manipulation.interlock import check
from robot_manipulation.kinematics import Kinematics, shape_points
from robot_simulation import config

CFG = config.station()
LIMIT = config.rim_height(CFG) + CFG['rim_clearance']


@pytest.fixture(scope='module')
def kin():
    path = Path(get_package_share_directory('rail_arm_description')) / 'urdf/rail_arm.urdf.xacro'
    return Kinematics(subprocess.run(['xacro', str(path)], capture_output=True, text=True, check=True).stdout)


def pose(rail, j2=0.0469, j3=1.1329):
    return [rail, 0.0, j2, j3, 0.0, np.pi - j2 - j3, 0.0]


def test_fk_and_lowest_point(kin):
    q = pose(1.0)
    tcp = kin.fk('suction_tcp', q)[0]
    assert np.allclose(tcp[:3, 3], [1.25, 0.34, 1.22], atol=1e-3)
    assert kin.lowest(q)[0] == pytest.approx(1.22, abs=0.003)
    held = ('suction_tcp', shape_points('box', (0.1, 0.1, 0.11)) + [0, 0, 0.055])
    assert kin.lowest(q, held)[0] == pytest.approx(1.11, abs=0.003)


def test_rail_move_with_the_tool_up_is_allowed(kin):
    assert check(kin, ['rail_joint'], [[1.5]], pose(1.0), None, LIMIT) is None


def test_rail_move_with_the_tool_in_a_tote_is_refused(kin):
    low = pose(1.0, 0.5, 1.6)
    assert kin.lowest(low)[0] < LIMIT
    assert 'may not move' in check(kin, ['rail_joint'], [[1.5]], low, None, LIMIT)
    assert check(kin, ['joint2'], [[0.6]], low, None, LIMIT) is None        # the arm alone may move


def test_held_item_counts(kin):
    held = ('suction_tcp', shape_points('box', (0.1, 0.1, 0.25)) + [0, 0, 0.125])
    assert 'may not move' in check(kin, ['rail_joint'], [[1.5]], pose(1.0), held, LIMIT)


def test_dip_between_two_high_points_is_refused(kin):
    a, b = pose(1.0), pose(1.4)
    dip = pose(1.2, 0.5, 1.6)
    names = ['rail_joint'] + [f'joint{i}' for i in range(1, 7)]
    assert 'may not move' in check(kin, names, [a, dip, b], a, None, LIMIT)
    # joint1 swings through nothing low, but one long step may hide a dip as well
    assert check(kin, names, [a, b], a, None, LIMIT) is None


def test_slow_creep_is_not_missed(kin):
    low = pose(1.0, 0.5, 1.6)
    creep = [[1.0 + 0.00005 * i] for i in range(1, 100)]
    assert 'may not move' in check(kin, ['rail_joint'], creep, low, None, LIMIT)


def test_bad_trajectories(kin):
    assert check(kin, ['rail_joint'], [[float('nan')]], pose(1.0), None, LIMIT)
    assert check(kin, ['joint9'], [[0.0]], pose(1.0), None, LIMIT)
    assert check(kin, ['rail_joint'], np.zeros((0, 1)), pose(1.0), None, LIMIT)
