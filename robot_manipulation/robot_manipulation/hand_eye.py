"""Eye-in-hand calibration with a ChArUco board, on OpenCV alone. No ROS in here."""
import cv2
import numpy as np


class Board:

    def __init__(self, cfg):
        self.squares, self.square, marker = tuple(cfg['squares']), cfg['square_length'], cfg['marker_length']
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg['dictionary']))
        self.new = hasattr(cv2.aruco, 'CharucoDetector')        # OpenCV 4.7 changed this interface
        if self.new:
            self.board = cv2.aruco.CharucoBoard(self.squares, self.square, marker, self.dictionary)
            self.detector = cv2.aruco.CharucoDetector(self.board)
        else:
            self.board = cv2.aruco.CharucoBoard_create(*self.squares, self.square, marker, self.dictionary)

    def image(self, pixels_per_square):
        size = (self.squares[0] * pixels_per_square, self.squares[1] * pixels_per_square)
        return self.board.generateImage(size) if self.new else self.board.draw(size)

    def pose(self, image, k, least_corners=8):
        """Board in the camera frame (4 x 4) and the reprojection error in pixels, or None."""
        grey = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY) if image.ndim == 3 else image
        if self.new:
            corners, ids, _, _ = self.detector.detectBoard(grey)
        else:
            found, marker_ids, _ = cv2.aruco.detectMarkers(grey, self.dictionary)
            if marker_ids is None:
                return None
            _, corners, ids = cv2.aruco.interpolateCornersCharuco(found, marker_ids, grey, self.board)
        if ids is None or len(ids) < least_corners:
            return None
        n = self.squares[0] - 1                                 # corner id -> place on the board
        i = ids.ravel()
        points = np.column_stack([(i % n + 1) * self.square, (i // n + 1) * self.square, np.zeros(len(i))])
        k = np.asarray(k, float).reshape(3, 3)
        ok, r, t = cv2.solvePnP(points, corners.astype(float), k, None)
        if not ok:
            return None
        seen = cv2.projectPoints(points, r, t, k, None)[0]
        out = np.eye(4)
        out[:3, :3], out[:3, 3] = cv2.Rodrigues(r)[0], t.ravel()
        return out, float(np.sqrt(np.mean(np.sum((seen - corners) ** 2, axis=2))))


def angle(r):
    return float(np.degrees(np.arccos(np.clip((np.trace(r) - 1) / 2, -1, 1))))


def solve(links, boards):
    """links: world pose of the camera's link for each sample; boards: board in the camera frame.

    Returns the camera in the link frame and how far the board, which stands still, seems to move: mm and degrees.
    """
    if len(links) < 5:
        raise ValueError('at least 5 samples are needed, better 15')
    turns = [angle(links[0][:3, :3].T @ t[:3, :3]) for t in links]
    if max(turns) < 15:
        raise ValueError(f'the views are too much alike (at most {max(turns):.0f} deg apart); tilt the camera more')
    r, t = cv2.calibrateHandEye([x[:3, :3] for x in links], [x[:3, 3] for x in links], [x[:3, :3] for x in boards],
                                [x[:3, 3] for x in boards], method=cv2.CALIB_HAND_EYE_PARK)
    camera = np.eye(4)
    camera[:3, :3], camera[:3, 3] = r, t.ravel()
    seen = np.array([a @ camera @ b for a, b in zip(links, boards)])
    centre = seen[:, :3, 3].mean(0)
    return (camera, 1000 * float(np.linalg.norm(seen[:, :3, 3] - centre, axis=1).max()),
            max(angle(seen[0][:3, :3].T @ x[:3, :3]) for x in seen))
