"""From the wrist camera to items: 2D boxes (YOLOv8), object clouds, suction points, and a height map of the tote."""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Item:
    item_class: str
    confidence: float
    centre: np.ndarray      # world, on the top face
    yaw: float              # of the long side of the flat patch
    patch: tuple            # long and short side of the flat patch, m
    height: float           # above the tote floor
    reason: str = ''        # why it cannot be sucked, empty if it can


def cloud(depth, k, camera):
    """World points of a depth image (h, w, 3). camera: world pose of the optical frame. Invalid depth gives NaN."""
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    z = np.where(np.isfinite(depth) & (depth > 0), depth, np.nan)
    p = np.stack([(u - k[2]) / k[0] * z, (v - k[5]) / k[4] * z, z], -1)
    return p @ camera[:3, :3].T + camera[:3, 3]


class HeightMap:
    """Highest point in each cell of a tote, from the floor. NaN where the camera saw nothing."""

    def __init__(self, points, centre, size, floor, cell=0.005):
        self.cell, self.floor = cell, floor
        self.origin = np.array([centre[0] - size[0] / 2, centre[1] - size[1] / 2])
        self.shape = (int(round(size[0] / cell)), int(round(size[1] / cell)))
        p = points.reshape(-1, 3)
        p = p[np.isfinite(p).all(1)]
        ij = np.floor((p[:, :2] - self.origin) / cell).astype(int)
        ok = (ij >= 0).all(1) & (ij < self.shape).all(1) & (p[:, 2] > floor - 0.02)
        ij, z = ij[ok], p[ok, 2] - floor
        self.z = np.full(self.shape, np.nan)
        flat = np.full(self.shape[0] * self.shape[1], -np.inf)
        np.maximum.at(flat, ij[:, 0] * self.shape[1] + ij[:, 1], z)
        flat = flat.reshape(self.shape)
        self.z[np.isfinite(flat)] = flat[np.isfinite(flat)]

    def centres(self):
        i, j = np.meshgrid(np.arange(self.shape[0]), np.arange(self.shape[1]), indexing='ij')
        return self.origin + (np.stack([i, j], -1) + 0.5) * self.cell

    def footprint(self, x, y, yaw, size, margin):
        """Cells under a rectangle."""
        d = self.centres() - [x, y]
        a = d[..., 0] * np.cos(yaw) + d[..., 1] * np.sin(yaw)
        b = -d[..., 0] * np.sin(yaw) + d[..., 1] * np.cos(yaw)
        return (np.abs(a) <= size[0] / 2 + margin) & (np.abs(b) <= size[1] / 2 + margin)

    def obstacles(self, skip=None, block=8, least=0.015, margin=0.001):
        """Boxes (centre, size) over everything that stands on the floor. skip: cells to leave out.

        margin: added on top. Less than the gap of the cups, or a neighbour of the same height is in the way.
        """
        z = np.where(np.isnan(self.z), 0.0, self.z)
        if skip is not None:
            z = np.where(skip, 0.0, z)
        out = []
        for i in range(0, self.shape[0], block):
            for j in range(0, self.shape[1], block):
                part = z[i:i + block, j:j + block]
                cells = np.argwhere(part > least)
                if len(cells) == 0:
                    continue
                h = float(part.max()) + margin
                lo, hi = cells.min(0) + [i, j], cells.max(0) + [i + 1, j + 1]
                a, b = self.origin + lo * self.cell, self.origin + hi * self.cell
                out.append(((*((a + b) / 2), self.floor + h / 2), (*(b - a), h)))
        return out

    def free_spots(self, size, margin=0.02, wall=0.065, prefer=None):
        """Places (x, y, yaw) where an item of this size can stand, the best first.

        wall: distance the tool centre keeps from the tote walls. prefer: x, y that a good place is near.
        """
        blocked = np.where(np.isnan(self.z), True, self.z > 0.012).astype(np.uint8)
        found = []
        for yaw, (sx, sy) in ((0.0, size[:2]), (np.pi / 2, (size[1], size[0]))):
            a, b = (int(np.ceil((s + 2 * margin) / self.cell)) | 1 for s in (sx, sy))
            hit = cv2.dilate(blocked, np.ones((a, b), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=1)
            c = self.centres()
            hi = self.origin + np.array(self.shape) * self.cell
            wx, wy = max(wall, sx / 2 + 0.01), max(wall, sy / 2 + 0.01)
            ok = (hit == 0) & (c[..., 0] > self.origin[0] + wx) & (c[..., 0] < hi[0] - wx) & (
                c[..., 1] > self.origin[1] + wy) & (c[..., 1] < hi[1] - wy)
            # Room around the place: distance to the next blocked cell
            room = cv2.distanceTransform((1 - blocked).astype(np.uint8), cv2.DIST_L2, 5) * self.cell
            for i, j in np.argwhere(ok):
                away = 0.0 if prefer is None else np.hypot(*(c[i, j] - prefer))
                found.append((away - 0.5 * min(room[i, j], 0.12), float(c[i, j][0]), float(c[i, j][1]), yaw))
        found.sort()
        return [f[1:] for f in found]


def suction_point(points, floor, least_patch=0.058):
    """Fit the top face in an object cloud (n, 3). Returns centre, yaw, patch and the reason it cannot be sucked."""
    import open3d as o3d
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points)).voxel_down_sample(0.003)
    if len(pc.points) < 30:
        return None, 0.0, (0.0, 0.0), 'too few points on the item'
    labels = np.array(pc.cluster_dbscan(eps=0.012, min_points=6))
    if labels.max() < 0:
        return None, 0.0, (0.0, 0.0), 'no solid object in the box'
    p = np.asarray(pc.points)
    p = p[labels == np.bincount(labels[labels >= 0]).argmax()]
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(p))
    if len(p) < 30:
        return None, 0.0, (0.0, 0.0), 'too few points on the item'
    o3d.utility.random.seed(0)
    plane, inliers = pc.segment_plane(0.004, 3, 200)
    normal = np.array(plane[:3]) * np.sign(plane[2] or 1.0)
    face = p[inliers]
    (cx, cy), (w, h), angle = cv2.minAreaRect(face[:, :2].astype(np.float32))
    yaw = np.radians(angle) + (0.0 if w >= h else np.pi / 2)
    yaw = (yaw + np.pi / 2) % np.pi - np.pi / 2
    patch = (max(w, h), min(w, h))
    centre = np.array([cx, cy, np.median(face[:, 2])])
    fill = len(face) * 0.003 ** 2 / max(w * h, 1e-9)
    reason = ''
    if normal[2] < 0.985:
        reason = 'the largest face is tilted'
    elif patch[1] < least_patch or fill < 0.6:
        reason = f'no flat patch of 60 x 60 mm (found {1000 * patch[0]:.0f} x {1000 * patch[1]:.0f} mm)'
    return centre, yaw, patch, reason


class Detector:

    def __init__(self, weights, confidence=0.5, device=None):
        """device: None = the graphics card if there is one, 'cpu' = slower, but saves about 0.6 GB of memory."""
        from ultralytics import YOLO
        self.model, self.confidence, self.device = YOLO(str(weights)), confidence, device or None
        if self.device == 'cpu':
            import torch
            torch.set_num_threads(2)                        # the simulation needs the other cores
        self(np.zeros((480, 640, 3), np.uint8))             # the first call is slow; not in the first pick
        import open3d  # noqa: F401  (the same)

    def __call__(self, rgb):
        """List of (class, confidence, x0, y0, x1, y1)."""
        r = self.model.predict(rgb[..., ::-1], conf=self.confidence, device=self.device, verbose=False)[0]
        return [(r.names[int(c)], float(s), *map(float, b))
                for b, s, c in zip(r.boxes.xyxy.cpu(), r.boxes.conf.cpu(), r.boxes.cls.cpu())]


def locate(detections, points, floor):
    """Turn 2D boxes into items. points: from cloud()."""
    out = []
    h, w = points.shape[:2]
    for name, confidence, x0, y0, x1, y1 in detections:
        p = points[max(0, int(y0)):min(h, int(y1) + 1), max(0, int(x0)):min(w, int(x1) + 1)].reshape(-1, 3)
        p = p[np.isfinite(p).all(1)]
        p = p[p[:, 2] > floor + 0.01]
        centre, yaw, patch, reason = suction_point(p, floor)
        if centre is not None:
            out.append(Item(name, confidence, centre, yaw, patch, centre[2] - floor, reason))
    return out
