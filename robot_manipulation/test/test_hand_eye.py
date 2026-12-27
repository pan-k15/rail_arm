"""The calibration finds a known camera position from rendered pictures of the board."""
import cv2
import numpy as np
import pytest

from robot_manipulation.hand_eye import Board, angle, solve

BOARD = {'dictionary': 'DICT_4X4_50', 'squares': [7, 5], 'square_length': 0.035, 'marker_length': 0.026}
K = np.array([[470.0, 0, 320], [0, 470, 240], [0, 0, 1]])


def pose(rotation, position):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = cv2.Rodrigues(np.array(rotation, float))[0], position
    return t


def picture(board, camera_from_board):
    flat = board.image(80)
    s = board.square / 80
    h = K @ camera_from_board[:3, [0, 1, 3]] @ np.diag([s, s, 1.0])
    return cv2.warpPerspective(flat, h, (640, 480), flags=cv2.INTER_AREA, borderValue=128)


def views(n):
    """World poses of the link, for a camera that looks down on the board from about 0.4 m."""
    rng = np.random.default_rng(3)
    camera = pose([0.05, -0.03, 1.5], [0.01, -0.12, 0.11])
    world_board = pose([np.pi, 0, 0], [1.0, 0.69, 0.65])        # face up: its z axis points into the table
    links = []
    for _ in range(n):
        look = pose([np.pi, 0, 0], [1.12, 0.6, 1.05]) @ pose(rng.uniform(-0.35, 0.35, 3), rng.uniform(-0.03, 0.03, 3))
        links.append(look @ np.linalg.inv(camera))
    return camera, world_board, links


def test_finds_the_camera():
    board = Board(BOARD)
    camera, world_board, links = views(15)
    seen = []
    for link in links:
        found = board.pose(picture(board, np.linalg.inv(link @ camera) @ world_board), K)
        seen.append((link, found[0]) if found and found[1] < 1.0 else None)
    good = [s for s in seen if s]
    assert len(good) >= 10
    result, mm, _ = solve(*zip(*good))
    assert np.linalg.norm(result[:3, 3] - camera[:3, 3]) < 0.004
    assert angle(result[:3, :3].T @ camera[:3, :3]) < 0.5
    assert mm < 5


def test_too_few_or_too_similar_views_are_refused():
    camera, world_board, links = views(6)
    boards = [np.linalg.inv(x @ camera) @ world_board for x in links]
    with pytest.raises(ValueError, match='at least 5'):
        solve(links[:3], boards[:3])
    with pytest.raises(ValueError, match='too much alike'):
        solve([links[0]] * 6, [boards[0]] * 6)


def test_no_board_in_the_picture():
    assert Board(BOARD).pose(np.full((480, 640), 128, np.uint8), K) is None
