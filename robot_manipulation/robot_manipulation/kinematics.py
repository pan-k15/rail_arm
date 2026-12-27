"""Forward kinematics of the whole robot for many joint states at once, and the points of the tool."""
import numpy as np
from urdf_parser_py.urdf import URDF, Box, Cylinder

JOINTS = ['rail_joint'] + [f'joint{i}' for i in range(1, 7)]
TOOL_LINKS = ('flange', 'gripper_link', 'suction_cups', 'wrist_camera')


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def transform(origin):
    t = np.eye(4)
    if origin is not None:
        t[:3, :3], t[:3, 3] = rpy_matrix(origin.rpy or (0, 0, 0)), origin.xyz or (0, 0, 0)
    return t


def shape_points(kind, size):
    """Points whose convex hull holds the shape. size: box x, y, z; cylinder radius, length."""
    if kind == 'box':
        return np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * np.array(size) / 2
    a = np.arange(12) * np.pi / 6
    r = size[0] / np.cos(np.pi / 12)
    return np.array([[r * np.cos(x), r * np.sin(x), z] for x in a for z in (-size[1] / 2, size[1] / 2)])


class Kinematics:

    def __init__(self, urdf):
        self.robot = URDF.from_xml_string(urdf)
        limits = [self.robot.joint_map[j].limit for j in JOINTS]
        self.limits = np.array([[x.lower for x in limits], [x.upper for x in limits]])
        self.tool_points = {}
        for link in TOOL_LINKS:
            if link not in self.robot.link_map:
                continue
            points = []
            for c in self.robot.link_map[link].collisions:
                g, t = c.geometry, transform(c.origin)
                if isinstance(g, Box):
                    p = shape_points('box', g.size)
                elif isinstance(g, Cylinder):
                    p = shape_points('cylinder', (g.radius, g.length))
                else:
                    raise ValueError(f'{link}: only boxes and cylinders are supported')
                points.append(p @ t[:3, :3].T + t[:3, 3])
            self.tool_points[link] = np.vstack(points)

    def fk(self, link, q):
        """World pose of a link, shape (n, 4, 4). q: (n, 7) in the order of JOINTS."""
        q = np.atleast_2d(np.asarray(q, float))
        t = np.tile(np.eye(4), (len(q), 1, 1))
        for name in self.robot.get_chain('world', link, links=False):
            j = self.robot.joint_map[name]
            t = t @ transform(j.origin)
            if j.type == 'fixed':
                continue
            v, a, m = q[:, JOINTS.index(name)], np.array(j.axis, float), np.tile(np.eye(4), (len(q), 1, 1))
            if j.type == 'prismatic':
                m[:, :3, 3] = v[:, None] * a
            else:
                k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                m[:, :3, :3] += np.sin(v)[:, None, None] * k + (1 - np.cos(v))[:, None, None] * (k @ k)
            t = t @ m
        return t

    def lowest(self, q, held=None):
        """Height of the lowest point of the tool, camera and held item. held: (link, points in that link)."""
        parts = list(self.tool_points.items()) + ([held] if held else [])
        low = [(p @ np.swapaxes(self.fk(link, q)[:, :3, :3], 1, 2)
                + self.fk(link, q)[:, None, :3, 3])[:, :, 2].min(axis=1) for link, p in parts]
        return np.min(low, axis=0)
