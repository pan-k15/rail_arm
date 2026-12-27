"""Collision objects of the station, from rail_station.yaml. The rail itself is part of the robot model."""
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive


def box_object(name, boxes, frame='world'):
    """boxes: list of (centre, size)."""
    out = CollisionObject(id=name, operation=CollisionObject.ADD)
    out.header.frame_id = frame
    out.pose.orientation.w = 1.0
    for centre, size in boxes:
        out.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(s) for s in size]))
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(c) for c in centre)
        pose.orientation.w = 1.0
        out.primitive_poses.append(pose)
    return out


def station_objects(cfg, wall=0.01):
    """Tote walls are thickened outwards to wall, so the planner cannot step through them."""
    (tx, ty, tz), w, top = cfg['tote']['size'], cfg['tote']['wall'], cfg['stand']['top']
    out = [box_object('floor', [((1.5, 0, -0.03), (8, 8, 0.05))])]
    for s, c in cfg['stations'].items():
        x, y, z = c['x'], c['y'], top + tz / 2
        sx, sy = cfg['stand']['size']
        out.append(box_object(f'stand_{s}', [((x, y, (top - 0.001) / 2), (sx, sy, top - 0.001))]))
        out.append(box_object(f'tote_{s}', [((x, y, top + w / 2), (tx, ty, w))] + [
            ((x + i * (tx / 2 - w + wall / 2), y, z), (wall, ty + 2 * (wall - w), tz)) for i in (-1, 1)] + [
            ((x, y + i * (ty / 2 - w + wall / 2), z), (tx + 2 * (wall - w), wall, tz)) for i in (-1, 1)]))
    p = cfg['light_curtain_posts']
    for side, c in cfg['light_curtains'].items():
        out.append(box_object(f'light_curtain_{side}', [
            ((c['x'], y, p['height'] / 2), (p['size'], p['size'], p['height'])) for y in (p['emitter_y'], p['receiver_y'])]))
    for side, c in cfg['estops'].items():
        out.append(box_object(f'estop_{side}', [((c['x'], c['y'], 0.505), (0.08, 0.08, 1.01))]))
    return out
