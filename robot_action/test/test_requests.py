"""Checks on a request, progress, and when the robot is free. The servers themselves: robot_tasks, test_mock_bringup."""
import pytest
from robot_interfaces.action import MoveRobot

from robot_action.robot_action_server import check, progress
from robot_manipulation.robot_watch import busy_reason

FREE = {'state': 'IDLE', 'fault': '', 'job': None, 'queues': {'1': [], '2': []}}


def test_requests():
    poses = {'stow': {}, 'scan': {}}
    assert check(MoveRobot.Goal(named_pose='stow'), poses) is None
    assert check(MoveRobot.Goal(speed=0.5), poses) is None
    assert 'known: scan, stow' in check(MoveRobot.Goal(named_pose='dance'), poses)
    for speed in (-0.1, 1.1, float('nan')):
        assert 'speed' in check(MoveRobot.Goal(speed=speed), poses)


def test_progress():
    assert progress([0, 0], [2, 1], [0, 0]) == 0
    assert progress([0, 0], [2, 1], [1, 0.5]) == pytest.approx(0.5)
    assert progress([1, 1], [1, 1], [1, 1]) == 1


def test_when_the_robot_is_free():
    assert busy_reason(True, None, False) == '' and busy_reason(True, FREE, False) == ''
    assert 'homed' in busy_reason(False, FREE, False)
    assert 'movement' in busy_reason(True, FREE, True)
    for change in ({'job': {'id': 1}}, {'queues': {'1': [{}]}}, {'state': 'PLACING'}):
        assert 'working' in busy_reason(True, {**FREE, **change}, False)
    assert 'fault: x' in busy_reason(True, {**FREE, 'fault': 'x'}, False)
