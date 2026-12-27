#!/usr/bin/env python3
"""Move items by hand: pick_place.py --ros-args -p use_sim_time:=true -p jobs:=[1,2,box_medium, ...]

jobs: from station, to station, class, repeated. Prints the time and the result of each.
"""
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor

from robot_manipulation.motion import Motion, MotionError
from robot_manipulation.vacuum_pick import PickError, VacuumPicker


def main():
    rclpy.init()
    node = rclpy.create_node('pick_place')
    jobs = node.declare_parameter('jobs', ['1', '2', 'box_medium']).value
    weights = node.declare_parameter('weights', 'models/items.pt').value
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    motion = Motion(node)
    picker = VacuumPicker(node, motion, weights)
    motion.wait_ready()
    good = 0
    for i in range(0, len(jobs), 3):
        a, b, name = int(jobs[i]), int(jobs[i + 1]), jobs[i + 2]
        t = node.get_clock().now()
        try:
            p = picker.pick(a, name)
            q = picker.place(b)
            text = f'from {p[0]:.3f}, {p[1]:.3f} to {q[0]:.3f}, {q[1]:.3f}'
            good += 1
        except (PickError, MotionError) as e:
            text = f'FAILED ({getattr(e, "kind", "motion")}): {e}'
        print(f'{name} {a}->{b}: {(node.get_clock().now() - t).nanoseconds * 1e-9:.1f} s {text}', flush=True)
        if picker.held:
            print('the item is still in the tool; stopping', flush=True)
            break
    motion.go('stow')
    print(f'{good} of {len(jobs) // 3} done', flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
