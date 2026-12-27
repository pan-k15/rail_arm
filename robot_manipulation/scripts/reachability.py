#!/usr/bin/env python3
"""Share of the tote volume the tool reaches from above, checked with MoveIt. Needs move_group, no motion.

ros2 run robot_manipulation reachability.py --ros-args -p stations:=[1,2,3,4] -p samples:=200
A point counts when the straight way down to it, from 0.08 m above, is free. Down to 50 mm above the tote floor,
and at least `margin` from the walls (the tool plate has to fit in).
"""
import threading
from collections import Counter

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor

from robot_manipulation.motion import JOINTS, Motion, tool_pose
from robot_simulation import config


def main():
    rclpy.init()
    node = rclpy.create_node('reachability')
    stations = node.declare_parameter('stations', [1, 2, 3, 4]).value
    samples = node.declare_parameter('samples', 200).value
    margin = node.declare_parameter('margin', 0.06).value
    executor = MultiThreadedExecutor(3)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    motion, cfg = Motion(node), config.station()
    motion.wait_ready()
    (tx, ty, _), wall = cfg['tote']['size'], cfg['tote']['wall']
    floor, rim = cfg['stand']['top'] + wall, config.rim_height(cfg)
    lo, hi = cfg['rail']['soft_limits']

    def free(p, rail):
        for yaw, seed in ((yaw, seed) for yaw in (0.0, np.pi / 2) for seed in motion.seeds(rail)):
            pre = motion.ik(tool_pose(p[0], p[1], p[2] + 0.08, yaw), seed)
            if pre and motion.line([tool_pose(*p, yaw)], [rail] + [pre[j] for j in JOINTS[1:]])[1] > 1 - 1e-6:
                return True
        return False
    for s in stations:
        c = cfg['stations'][s]
        u = np.random.default_rng(s).random((samples, 3))
        points = np.column_stack([c['x'] + (u[:, 0] - 0.5) * 2 * (tx / 2 - wall - margin),
                                  c['y'] + (u[:, 1] - 0.5) * 2 * (ty / 2 - wall - margin),
                                  floor + 0.05 + u[:, 2] * (rim - floor - 0.05)])
        fixed = aligned = 0
        missed, low = Counter(), []
        for p in points:
            home = cfg['rail']['home_x']
            fixed += free(p, c['x'] - home)
            rails = dict.fromkeys(round(min(hi, max(lo, p[0] - home + o)), 4) for o in motion.params['rail_offsets'])
            ok = any(free(p, r) for r in rails)
            if p[2] < 0.80:
                low.append(ok)
            if ok:
                aligned += 1
            else:
                x, y = p[0] - c['x'], p[1] - c['y']
                missed[f'{"left" if x < -0.1 else "right" if x > 0.1 else "middle"}, '
                       f'{"near" if y < -0.05 else "far" if y > 0.05 else "centre"}, '
                       f'{"low" if p[2] < 0.80 else "high"}'] += 1
        print(f'station {s}: rail at the centre {100 * fixed / samples:.1f} %, rail aligned '
              f'{100 * aligned / samples:.1f} % '
              f'({100 * np.mean(low):.1f} % below 0.80 m)  missed: {dict(missed.most_common(6))}', flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
