"""Clouds, height map, free places and suction points on made-up totes."""
import numpy as np
import pytest

from robot_manipulation.perception import HeightMap, cloud, suction_point

FLOOR = 0.653
CENTRE, SIZE = (1.0, 0.5), (0.58, 0.38)


def surface(x, y, sx, sy, z, yaw=0.0, noise=0.0, step=0.002):
    a, b = np.meshgrid(np.arange(-sx / 2, sx / 2, step), np.arange(-sy / 2, sy / 2, step))
    a, b = a.ravel(), b.ravel()
    c, s = np.cos(yaw), np.sin(yaw)
    rng = np.random.default_rng(0)
    return np.column_stack([x + c * a - s * b, y + s * a + c * b, z + rng.normal(0, noise, len(a)) if noise else
                            np.full(len(a), z)])


def tote(*items):
    return HeightMap(np.vstack([surface(*CENTRE, *SIZE, FLOOR), *items]), CENTRE, SIZE, FLOOR)


def test_cloud():
    k = [500.0, 0, 320, 0, 500, 240, 0, 0, 1]
    camera = np.array([[1.0, 0, 0, 1], [0, -1, 0, 2], [0, 0, -1, 3], [0, 0, 0, 1]])       # looks down
    depth = np.full((480, 640), 2.0, np.float32)
    depth[0, 0] = np.inf
    p = cloud(depth, k, camera)
    assert np.allclose(p[240, 320], [1, 2, 1])
    assert np.allclose(p[240, 420], [1.4, 2, 1])
    assert np.isnan(p[0, 0]).all()


def test_obstacles_cover_the_item_but_not_the_one_to_pick():
    m = tote(surface(0.9, 0.45, 0.1, 0.1, FLOOR + 0.09), surface(1.15, 0.5, 0.1, 0.1, FLOOR + 0.05))
    boxes = m.obstacles(skip=m.footprint(0.9, 0.45, 0.0, (0.1, 0.1), 0.012))
    lo = np.min([np.subtract(c, np.divide(s, 2)) for c, s in boxes], axis=0)
    hi = np.max([np.add(c, np.divide(s, 2)) for c, s in boxes], axis=0)
    assert np.allclose(lo[:2], [1.10, 0.45], atol=0.011) and np.allclose(hi[:2], [1.20, 0.55], atol=0.011)
    assert hi[2] == pytest.approx(FLOOR + 0.051, abs=0.0015)


def test_free_spots_keep_clear_of_items_walls_and_unseen_places():
    points = np.vstack([surface(*CENTRE, *SIZE, FLOOR), surface(0.9, 0.5, 0.2, 0.2, FLOOR + 0.1)])
    points = points[~((points[:, 0] > 1.2) & (points[:, 2] < FLOOR + 0.01))]              # not seen
    spots = HeightMap(points, CENTRE, SIZE, FLOOR).free_spots((0.12, 0.10, 0.09), 0.015)
    assert spots
    for x, y, yaw in spots:
        sx, sy = (0.12, 0.10) if yaw == 0 else (0.10, 0.12)
        assert x + sx / 2 < 1.2 and abs(y - 0.5) + sy / 2 < SIZE[1] / 2
        assert abs(x - 0.9) > 0.1 + sx / 2 or abs(y - 0.5) > 0.1 + sy / 2


def test_full_tote_has_no_free_spot():
    assert not tote(surface(*CENTRE, 0.5, 0.3, FLOOR + 0.1)).free_spots((0.12, 0.10, 0.09), 0.015)


def test_suction_point_on_a_turned_box():
    pytest.importorskip('open3d')
    top = surface(1.0, 0.5, 0.12, 0.09, FLOOR + 0.09, yaw=0.4, noise=0.0008)
    centre, yaw, patch, reason = suction_point(top, FLOOR)
    assert reason == ''
    assert np.allclose(centre, [1.0, 0.5, FLOOR + 0.09], atol=0.003)
    assert yaw == pytest.approx(0.4, abs=0.05)
    assert np.allclose(patch, (0.12, 0.09), atol=0.008)


def test_small_or_round_faces_are_refused():
    pytest.importorskip('open3d')
    assert 'no flat patch' in suction_point(surface(1, 0.5, 0.04, 0.04, FLOOR + 0.04), FLOOR)[3]
    a = np.linspace(0.05, np.pi - 0.05, 60)
    x = np.arange(-0.08, 0.08, 0.002)
    bottle = np.array([[1 + u, 0.5 + 0.03 * np.cos(t), FLOOR + 0.03 + 0.03 * np.sin(t)] for u in x for t in a])
    assert suction_point(bottle, FLOOR)[3]
