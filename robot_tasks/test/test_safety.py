"""Scanner mask, fields and the speed limit."""
import numpy as np

from robot_simulation import config
from robot_tasks.safety import SpeedLimit, masked, nearest, structure

CFG = config.station()
AREAS = structure(CFG)
ANGLES = np.radians(np.arange(-135, 136, 0.5))


def pose(x, y, yaw):
    t = np.eye(4)
    t[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
    t[:2, 3] = x, y
    return t


def scan(at, things):
    """Ranges of a scanner looking at discs (x, y, radius)."""
    r = np.full(len(ANGLES), np.inf)
    for x, y, radius in things:
        d = np.linalg.inv(at) @ [x, y, 0, 1]
        b, dist = np.arctan2(d[1], d[0]), np.hypot(d[0], d[1])
        hit = np.abs(ANGLES - b) < np.arcsin(min(1, radius / dist))
        r[hit] = np.minimum(r[hit], dist - radius)
    return r


def test_structure_is_masked_and_people_are_not():
    s = CFG['stations'][2]
    leg = (CFG['stand']['size'][0] - CFG['stand']['leg']) / 2
    on = np.array([[s['x'] + leg, s['y'] - 0.19], [1.0, 0.0], [CFG['light_curtains']['left']['x'], -0.6]])
    off = np.array([[1.0, -0.75], [s['x'], s['y']], [-0.4, 0.0]])
    assert masked(on, AREAS, 0.05).all()
    assert not masked(off, AREAS, 0.05).any()


def test_nearest_ignores_structure_and_sees_a_leg():
    at = pose(1.2, -0.2, -np.pi / 2)
    ey = CFG['estops']['left']
    assert nearest(scan(at, [(ey['x'], ey['y'], 0.024)]), ANGLES, at, AREAS, 0.05) == np.inf
    d = nearest(scan(at, [(1.2, -1.0, 0.065)]), ANGLES, at, AREAS, 0.05)
    assert abs(d - 0.735) < 0.01


def test_mask_follows_the_rail():
    """The same scan is structure at one rail position and a person at another."""
    ey = CFG['estops']['left']
    r = scan(pose(0.5, -0.2, -np.pi / 2), [(ey['x'], ey['y'], 0.024)])
    assert nearest(r, ANGLES, pose(0.5, -0.2, -np.pi / 2), AREAS, 0.05) == np.inf
    assert nearest(r, ANGLES, pose(1.5, -0.2, -np.pi / 2), AREAS, 0.05) < 0.8


def test_unusable_scans_stop():
    at = pose(1.2, -0.2, 0)
    assert nearest([], [], at, AREAS, 0.05) == 0
    assert nearest(np.full(len(ANGLES), np.nan), ANGLES, at, AREAS, 0.05) == 0
    assert nearest(np.r_[-np.inf, -np.inf, np.full(len(ANGLES) - 2, 9.0)], ANGLES, at, AREAS, 0.05) == 0


def test_most_restrictive_wins_and_full_speed_needs_a_clear_second():
    limit = SpeedLimit(1.0)
    assert limit.update(0.0, {'': 1.0}) == (1.0, '')
    assert limit.update(0.1, {'': 1.0, 'warning': 0.25, 'curtain': 0.0}) == (0.0, 'curtain')
    assert limit.update(0.5, {'': 1.0, 'warning': 0.25})[0] == 0.0
    assert limit.update(1.05, {'': 1.0})[0] == 0.0
    assert limit.update(1.2, {'': 1.0}) == (0.25, 'warning')
    assert limit.update(1.6, {'': 1.0}) == (1.0, '')


def test_estop_stays_until_reset():
    limit = SpeedLimit(1.0)
    limit.estop = True
    for t in range(5):
        assert limit.update(float(t), {'': 1.0}) == (0.0, 'e-stop')
    limit.estop = False
    assert limit.update(4.5, {'': 1.0})[0] == 0.0
    assert limit.update(5.6, {'': 1.0})[0] == 1.0
