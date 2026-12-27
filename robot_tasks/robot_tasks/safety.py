"""Scanner mask, protective fields and the speed limit that follows from them. No ROS in here.

This logic is for simulation and testing. It does not replace safety-rated hardware.
"""
from collections import deque

import numpy as np


def structure(cfg):
    """Floor areas (x0, y0, x1, y1) of everything fixed that the scanner can see."""
    def around(x, y, sx, sy):
        return x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2
    y0, y1 = cfg['rail']['structure_y']
    out = [(0.0, y0, cfg['rail']['length'], y1)]
    (sx, sy), leg = cfg['stand']['size'], cfg['stand']['leg']
    for s in cfg['stations'].values():
        out += [around(s['x'] + i * (sx - leg) / 2, s['y'] + j * (sy - leg) / 2, leg, leg) for i in (-1, 1) for j in (-1, 1)]
    p = cfg['light_curtain_posts']
    out += [around(c['x'], y, p['size'], p['size'])
            for c in cfg['light_curtains'].values() for y in (p['emitter_y'], p['receiver_y'])]
    return out + [around(c['x'], c['y'], 0.05, 0.05) for c in cfg['estops'].values()]


def masked(points, areas, margin):
    """True for each world point (n, 2) that lies on the known structure."""
    a = np.asarray(areas)
    x, y = points[:, :1], points[:, 1:2]
    return ((x > a[:, 0] - margin) & (y > a[:, 1] - margin) & (x < a[:, 2] + margin) & (y < a[:, 3] + margin)).any(1)


def nearest(ranges, angles, pose, areas, margin, least_points=2):
    """Distance to the nearest thing that is not known structure; inf if there is none, 0 if the scan is unusable.

    pose: 4 x 4 world pose of the scanner. least_points: so many points must be at least this near.
    """
    r = np.asarray(ranges, float)
    if len(r) == 0 or np.isnan(r).all():
        return 0.0
    if (r == -np.inf).sum() >= least_points:            # closer than the scanner can measure
        return 0.0
    ok = np.isfinite(r)
    r, a = r[ok], np.asarray(angles)[ok]
    p = np.column_stack([r * np.cos(a), r * np.sin(a), np.zeros(len(r))]) @ pose[:3, :3].T + pose[:3, 3]
    r = np.sort(r[~masked(p[:, :2], areas, margin)])
    return float(r[least_points - 1]) if len(r) >= least_points else float('inf')


class SpeedLimit:
    """The lowest demand of the last `hold` seconds, so the speed comes back only after everything is clear that long."""

    def __init__(self, hold):
        self.hold, self.demands = hold, deque()
        self.estop = False

    def update(self, now, demands):
        """demands: {reason: speed scale}. Returns the scale and the reason for it ('' at full speed)."""
        if self.demands and now < self.demands[-1][0]:      # the simulation was reset
            self.demands.clear()
        reason, scale = min(demands.items(), key=lambda d: d[1])
        if self.estop:
            reason, scale = 'e-stop', 0.0
        self.demands.append((now, scale, reason))
        while self.demands[0][0] < now - self.hold:
            self.demands.popleft()
        _, scale, reason = min(self.demands, key=lambda d: (d[1], -d[0]))
        return scale, reason if scale < 1.0 else ''
