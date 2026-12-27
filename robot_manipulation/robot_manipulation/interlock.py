"""The rule for every rail motion: tool, camera and held item stay clear of the tote rims while the rail moves."""
import numpy as np

from robot_manipulation.kinematics import JOINTS

STILL = 1e-4        # m of rail motion between two points that still counts as standing still


def check(kinematics, names, points, start, held, min_height):
    """None if the trajectory is allowed, otherwise the reason.

    names, points: the trajectory, (n, len(names)). start: the current position of all JOINTS.
    """
    unknown = [n for n in names if n not in JOINTS]
    if unknown:
        return f'unknown joints {unknown}'
    points = np.asarray(points, float)
    if points.ndim != 2 or not len(points) or not np.isfinite(points).all():
        return 'the trajectory has no valid points'
    q = np.tile(np.asarray(start, float), (len(points) + 1, 1))
    for i, n in enumerate(names):
        q[1:, JOINTS.index(n)] = points[:, i]
    step = np.abs(np.diff(q[:, 0]))
    if not (step > STILL).any() and abs(q[-1, 0] - q[0, 0]) <= STILL:
        return None
    # Any slow creep counts as well: from the first to the last point where the rail is not at rest
    moved = np.flatnonzero(step > STILL / len(step))
    a, b = moved[0], moved[-1] + 1
    fine = []
    for i in range(a, b):       # look between the points too
        n = max(2, int(np.abs(q[i + 1] - q[i]).max() / 0.02) + 1)
        fine.append(q[i] + (q[i + 1] - q[i]) * np.linspace(0, 1, n)[:, None])
    low = kinematics.lowest(np.vstack(fine), held).min()
    if low < min_height:
        return (f'the rail may not move: tool or held item gets down to {low:.3f} m, '
                f'the limit is {min_height:.3f} m (tote rim + clearance)')
    return None
