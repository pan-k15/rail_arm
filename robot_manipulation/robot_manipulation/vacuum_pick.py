"""Look, pick, carry and place with the vacuum tool, from above only."""
import math
import threading
import time
from pathlib import Path

import numpy as np
import yaml
from rclpy.callback_groups import ReentrantCallbackGroup
from robot_interfaces.msg import VacuumState
from std_srvs.srv import SetBool

from robot_manipulation.camera import Camera
from robot_manipulation.motion import JOINTS, MotionError, tool_pose
from robot_manipulation.perception import Detector, HeightMap, cloud, locate
from robot_simulation import config


class PickError(RuntimeError):
    """A pick or place that failed with the robot in a safe state. kind groups the reasons for reports."""

    def __init__(self, kind, text):
        super().__init__(text)
        self.kind = kind


def lying(size, patch, height):
    """Which face of a box lies on top: its long and short side and the height, from the measured patch and height.

    The patch can be cut off at the edge of the picture, so the height alone has to be able to decide."""
    faces = [(size[0], size[1], size[2]), (size[0], size[2], size[1]), (size[1], size[2], size[0])]
    faces = [(max(a, b), min(a, b), h) for a, b, h in faces]
    return min(faces, key=lambda f: abs(f[0] - patch[0]) + abs(f[1] - patch[1]) + 3 * abs(f[2] - height))


class VacuumPicker:

    def __init__(self, node, motion, weights, hand_eye='', device=None):
        self.node, self.motion, self.p = node, motion, motion.params
        self.cfg, self.items = config.station(), config.items()
        if not Path(weights).is_file():
            raise FileNotFoundError(f'no detector weights at {Path(weights).resolve()}; make_dataset.py and '
                                    'train_detector.py create them')
        self.detector = Detector(weights, self.p['detection_confidence'], device)
        self.hand_eye = yaml.safe_load(Path(hand_eye).read_text()) if hand_eye else None
        self.floor = self.cfg['stand']['top'] + self.cfg['tote']['wall']
        self.clear = config.rim_height(self.cfg) + self.cfg['rim_clearance'] + 0.01
        self.gripped, self.pressure, self.held = False, 0.0, None
        group = ReentrantCallbackGroup()
        self.camera = Camera(node, group)
        node.create_subscription(VacuumState, 'vacuum/state', self._on_state, 10, callback_group=group)
        self.valve = node.create_client(SetBool, 'vacuum/set', callback_group=group)

    def _on_state(self, msg):
        self.gripped, self.pressure = msg.gripped, msg.pressure_kpa

    def _wait_until(self, condition, timeout):
        """Wait in ROS time, with a wall-clock limit in case the clock stands still."""
        def now():
            return self.node.get_clock().now().nanoseconds * 1e-9
        end, wall = now() + timeout, time.monotonic() + 10 * timeout + 2
        while not condition():
            if now() > end or time.monotonic() > wall:
                return False
            threading.Event().wait(0.01)
        return True

    def set_valve(self, on):
        if not self.valve.wait_for_service(2.0):
            raise MotionError('the vacuum valve does not answer')
        self.motion.call(self.valve, SetBool.Request(data=on), 5.0)

    # ---- looking

    def rail_at(self, x):
        lo, hi = self.cfg['rail']['soft_limits']
        return min(hi, max(lo, x - self.cfg['rail']['home_x']))

    def look(self, station, shift=0.0, on_step=lambda _: None):
        """Move the camera over a tote (rail and arm together). Returns its items and its height map."""
        c = self.cfg['stations'][station]
        self.motion.go({'rail_joint': self.rail_at(c['x'] - self.p['camera_offset_x'] + shift), **self.motion.states['scan']})
        on_step('DETECTING')
        for _ in range(3):
            shot = self.camera.take()
            if shot is not None:
                break
        else:
            raise PickError('camera', 'the wrist camera sends no images')
        rgb, depth, k = shot
        points = cloud(depth, k, self.motion.camera_pose(self.hand_eye))
        rim = config.rim_height(self.cfg)
        points[points[..., 2] > rim] = np.nan               # the held item and the rims are not inside the tote
        (tx, ty, _), wall = self.cfg['tote']['size'], self.cfg['tote']['wall'] + 0.004
        inside = (np.abs(points[..., 0] - c['x']) < tx / 2 - wall) & (np.abs(points[..., 1] - c['y']) < ty / 2 - wall)
        points[~inside] = np.nan
        tote = HeightMap(points, (c['x'], c['y']), (tx - 2 * wall, ty - 2 * wall), self.floor)
        return locate(self.detector(rgb), points, self.floor), tote

    # ---- reaching

    def reach(self, spots, z, held=0.0):
        """The first of the spots (x, y, yaw) the tool gets down to in a straight line from above the rims.

        Returns the rail and arm pose above it, the height of that pose and the spot. held: height of the item under
        the cups. Square on to the spot comes first, for all spots; then other rail positions.
        """
        high = max(self.clear + held, z + self.p['approach_height'])
        blocked, tried = False, set()
        for offset in self.p['rail_offsets']:
            for x, y, yaw in spots:
                rail = self.rail_at(x + offset)
                if (key := (round(rail, 3), x, y, yaw)) in tried:
                    continue
                tried.add(key)
                for seed in self.motion.seeds(rail):
                    # The end pose first: it rules out most of them, and costs a fraction of the whole path
                    if self.motion.ik(tool_pose(x, y, z, yaw), seed) is None:
                        continue
                    blocked = True
                    arm = self.motion.ik(tool_pose(x, y, high, yaw), seed)
                    if arm is None:
                        continue
                    q = [rail] + [arm[j] for j in JOINTS[1:]]
                    if self.motion.line([tool_pose(x, y, z, yaw)], q)[1] > 1 - 1e-6:
                        return {'rail_joint': rail, **arm}, high, (x, y, yaw)
        x, y, _ = spots[0]
        raise PickError('reach', f'item at {x:.3f}, {y:.3f}, {z:.3f}: '
                        + ('the way down is blocked' if blocked else 'no free arm pose') + ' from every rail position')

    def rise(self, x, y, high, yaw):
        """Straight up out of the tote. If that is blocked after the first part, the planner finds the rest."""
        height = self.motion.tcp()[2, 3]
        if self.motion.go_line([tool_pose(x, y, high, yaw)], least=min(1.0, self.p['lift_height'] / max(high - height, 1e-3))) < 1:
            self.motion.go('stow')

    # ---- pick

    def pick(self, station, item_class, on_step=lambda _: None):
        """Pick one item of the class. The tool ends above the rims with the item in it."""
        if 'vacuum' not in self.items['classes'][item_class]['tools']:
            raise PickError('tool', f'the vacuum tool cannot pick {item_class}')
        problems = []
        for shift in self.p['look_shifts']:                 # the ends of the tote are only seen from the side
            on_step('MOVING_RAIL')
            found, tote = self.look(station, shift, on_step)
            found = [i for i in found if i.item_class == item_class]
            good = [i for i in found if not i.reason]
            problems += [('patch', i.reason) for i in found if i.reason]
            on_step('PICKING')
            for item in sorted(good, key=lambda i: (-round(i.height, 2), -i.patch[1])):
                try:
                    return self.pick_item(item, tote)
                except PickError as e:
                    if e.kind != 'reach':
                        raise
                    problems.append(('reach', str(e)))
            if good:                                        # another view does not make them easier to reach
                break
        if problems:
            kind = 'reach' if any(k == 'reach' for k, _ in problems) else 'patch'
            raise PickError(kind, '; '.join(dict.fromkeys(t for k, t in problems if k == kind)))
        raise PickError('not found', f'no {item_class} seen in the tote of station {station}')

    def pick_item(self, item, tote):
        c = self.items['classes'][item.item_class]
        x, y, top = item.centre
        a, b, height = lying(c['size'], item.patch, item.height)
        own = tote.footprint(x, y, item.yaw, (max(a, item.patch[0]), max(b, item.patch[1])), 0.012)
        self.motion.obstacles('tote_items', tote.obstacles(skip=own))
        try:
            target = top + self.p['contact_gap']
            pose, high, (_, _, yaw) = self.reach([(x, y, item.yaw), (x, y, item.yaw + math.pi / 2)], target)
            self.motion.go(pose)
            self.motion.go_line([tool_pose(x, y, target + self.p['approach_height'], yaw)])
            for attempt in range(self.p['grip_attempts']):
                try:                                        # a little lower the second time, if nothing is in the way
                    self.motion.go_line([tool_pose(x, y, target - 1.5 * attempt * self.p['contact_gap'], yaw)],
                                        speed=self.p['approach_speed'])
                except MotionError:
                    if attempt:
                        continue
                    raise
                self.set_valve(True)                        # only now: gripped on the way, the item would be pushed down
                if self._wait_until(lambda: self.gripped, self.p['grip_timeout']):
                    break
                self.set_valve(False)
            else:
                self.rise(x, y, high, yaw)
                raise PickError('grip', f'no grip on {item.item_class} after {self.p["grip_attempts"]} attempts')
            along = abs(math.cos(yaw - item.yaw)) > 0.7
            size = (a, b, height) if along else (b, a, height)
            self.held = (item.item_class, size)
            self.motion.hold(size, self.p['contact_gap'], c['max_speed'])
            self.rise(x, y, self.clear + height + self.p['contact_gap'], yaw)
            if not self.gripped:
                self.release()
                raise PickError('lost', f'{item.item_class} fell off on the way out of the tote')
        finally:
            self.motion.obstacles('tote_items', [])
        return x, y

    def release(self):
        self.set_valve(False)
        self._wait_until(lambda: self.pressure > -1.0, 1.0)
        self.motion.drop()
        self.held = None

    # ---- place

    def place(self, station, on_step=lambda _: None):
        """Put the held item in a free place of a tote. The item stays in the tool if there is none."""
        on_step('TRANSFERRING')
        _, tote = self.look(station)
        on_step('PLACING')
        if not self.gripped:
            name = self.held[0]
            self.release()
            raise PickError('lost', f'{name} fell off during the transfer')
        size = self.held[1]
        spots, chosen = tote.free_spots(size, self.p['place_margin']), []
        for s in spots:                                     # the best few that are really different places
            if all(math.hypot(s[0] - o[0], s[1] - o[1]) > self.p['place_spacing'] or s[2] != o[2] for o in chosen):
                chosen.append(s)
            if len(chosen) == self.p['place_candidates']:
                break
        if not chosen:
            raise PickError('tote full', f'no free place for {self.held[0]} in the tote of station {station}')
        self.motion.obstacles('tote_items', tote.obstacles())
        try:
            z = self.floor + size[2] + self.p['contact_gap'] + self.p['release_height']
            try:
                pose, high, (x, y, yaw) = self.reach(chosen, z, size[2])
            except PickError as e:
                raise PickError('reach', f'none of {len(chosen)} free places in the tote of station {station} is in '
                                'reach') from e
            self.motion.go(pose)
            self.motion.go_line([tool_pose(x, y, z, yaw)], speed=self.p['place_speed'])
            self.release()
            self.rise(x, y, self.clear, yaw)
        finally:
            self.motion.obstacles('tote_items', [])
        return x, y
