#!/usr/bin/env python3
"""Render training images of the item classes in Gazebo, with YOLO labels.

make_dataset.py --out datasets/items --images 400
Each world holds many totes with random items, each with its own camera near the scan pose. Nothing moves, so the
labels follow exactly from the poses.
"""
import argparse
import math
import os
import signal
import subprocess
import tempfile
import threading
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory

from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node, NodeOptions

from robot_manipulation.kinematics import Kinematics
from robot_manipulation.motion import Motion
from robot_simulation import config, world

WIDTH, HEIGHT, FOV = 640, 480, 1.2


def random_items(rng, cfg, classes):
    """Class, x, y (from the tote centre), yaw, lying, without overlap."""
    (tx, ty, _), out = cfg['tote']['size'], []
    for _ in range(rng.integers(1, 12)):
        name = str(rng.choice(list(classes)))
        c = classes[name]
        lying = c['shape'] == 'cylinder' and rng.random() < 0.3
        r = (math.hypot(*c['size']) if lying else math.hypot(*c['size'][:2]) if c['shape'] == 'box' else c['size'][0]) / 2
        for _ in range(30):
            x, y = rng.uniform(-tx / 2 + r, tx / 2 - r), rng.uniform(-ty / 2 + r, ty / 2 - r)
            if all(math.hypot(x - o[1], y - o[2]) > 0.85 * (r + o[5]) + 0.004 for o in out):
                out.append((name, x, y, rng.uniform(-math.pi, math.pi), lying, r))
                break
    return out


def corners(c, lying):
    if c['shape'] == 'box':
        s = np.array(c['size']) / 2
        return np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)]) * s
    r, h = c['size'][0] / 2, c['size'][1] / 2
    a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    p = np.vstack([np.column_stack([r * np.cos(a), r * np.sin(a), np.full(24, z)]) for z in (-h, h)])
    return p[:, [2, 1, 0]] if lying else p


def rpy(m):
    return math.atan2(m[2, 1], m[2, 2]), math.asin(-np.clip(m[2, 0], -1, 1)), math.atan2(m[1, 0], m[0, 0])


def make_world(rng, cfg, classes, kinematics, scan, count):
    floor, base = cfg['stand']['top'] + cfg['tote']['wall'], cfg['stations'][2]
    focal = WIDTH / 2 / math.tan(FOV / 2)
    out, labels, names = [], [], list(classes)
    light = rng.uniform(0.45, 0.95)
    for n in range(count):
        ox, oy = 2.0 * (n % 8), 2.0 * (n // 8)
        out.append(world.station_sdf({**cfg, 'stations': {0: {'x': ox, 'y': oy}}}, 0)
                   .replace('_0"', f'_{n}"'))
        q = np.array(scan) + rng.normal(0, [0.03, 0.05, 0.03, 0.03, 0.04, 0.04, 0])
        q[0] = scan[0] + rng.uniform(-0.05, 0.05)
        cam = kinematics.fk('wrist_camera', q)[0]
        opt = kinematics.fk('wrist_camera_optical_frame', q)[0]
        shift = np.array([ox - base['x'], oy - base['y'], 0])
        cam[:3, 3] += shift
        opt[:3, 3] += shift
        r, p, y = rpy(cam[:3, :3])
        x, yy, z = cam[:3, 3]
        out.append(
            f'<model name="camera_{n}"><static>true</static><pose>{x} {yy} {z} {r} {p} {y}</pose><link name="l">'
            f'<sensor name="c{n}" type="camera"><topic>c{n}</topic><update_rate>2</update_rate><always_on>1</always_on><camera>'
            f'<horizontal_fov>{FOV}</horizontal_fov><image><width>{WIDTH}</width><height>{HEIGHT}</height></image>'
            f'<clip><near>0.05</near><far>3</far></clip>'
            '</camera></sensor></link></model>\n')
        rows = []
        for k, (name, ix, iy, yaw, lying, _) in enumerate(random_items(rng, cfg, classes)):
            c = dict(classes[name])
            c['color'] = [float(np.clip(v * rng.uniform(0.8, 1.2) + rng.normal(0, 0.03), 0, 1)) for v in c['color']]
            height = c['size'][0] if lying else world.item_height(c)
            zc = floor + height / 2
            sdf = world.item_sdf(f'thing_{n}_{k}', c, (0, 0, 0), 0)
            start = sdf.index('<pose>')
            end = sdf.index('</pose>') + 7
            tilt = math.pi / 2 if lying else 0
            out.append(sdf[:start] + f'<static>true</static><pose>{ox + ix} {oy + iy} {zc} 0 {tilt} {yaw}</pose>' + sdf[end:])
            cy, sy = math.cos(yaw), math.sin(yaw)
            w = corners(c, lying) @ np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]).T + [ox + ix, oy + iy, zc]
            v = (w - opt[:3, 3]) @ opt[:3, :3]
            u = v[:, :2] / v[:, 2:] * focal + [WIDTH / 2, HEIGHT / 2]
            a, b = u.min(0), u.max(0)
            ca, cb = np.clip(a, 0, [WIDTH, HEIGHT]), np.clip(b, 0, [WIDTH, HEIGHT])
            if np.prod(cb - ca) < 0.35 * np.prod(b - a):
                continue
            rows.append((names.index(name), *((ca + cb) / 2 / [WIDTH, HEIGHT]), *((cb - ca) / [WIDTH, HEIGHT])))
        labels.append(rows)
    head = (f'<?xml version="1.0"?><sdf version="1.10"><world name="dataset">'
            '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>'
            f'<scene><ambient>{light * 0.8} {light * 0.8} {light * 0.8} 1</ambient><background>0.8 0.85 0.9 1</background>'
            '<shadows>false</shadows></scene><light name="sun" type="directional"><pose>0 0 10 0 0 0</pose>'
            f'<diffuse>{light} {light} {light} 1</diffuse><direction>{rng.uniform(-0.5, 0.5)} {rng.uniform(-0.5, 0.5)} -0.9</direction></light>')
    grey = rng.uniform(0.4, 0.8)
    ground = world.static('ground', (7, 7, 0), '<visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane>'
                          f'</geometry><material><ambient>{grey} {grey} {grey} 1</ambient><diffuse>{grey} {grey} {grey} 1</diffuse>'
                          '</material></visual>')
    return head + ground + ''.join(out) + '</world></sdf>', labels


def render(sdf, count, timeout=120.0):
    """One BGR image from each camera of the world. Gazebo renders a camera only while somebody listens to it."""
    images, seen, done = {}, Counter(), threading.Event()
    partition = f'dataset_{os.getpid()}'
    options = NodeOptions()
    options.partition = partition
    node = Node(options)

    def listener(n):
        def on_image(msg):
            seen[n] += 1
            if seen[n] == 2:        # the first frame can come before everything is loaded
                images[n] = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)[..., ::-1].copy()
                if len(images) == count:
                    done.set()
        return on_image
    for n in range(count):
        node.subscribe(Image, f'/c{n}', listener(n))
    server = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', str(sdf)], start_new_session=True,
                              env={**os.environ, 'GZ_PARTITION': partition},
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        if not done.wait(timeout):
            raise RuntimeError(f'only {len(images)} of {count} cameras gave an image')
    finally:
        os.killpg(server.pid, signal.SIGKILL)
        server.wait()
    return images


def main():
    a = argparse.ArgumentParser()
    a.add_argument('--out', default='datasets/items')
    a.add_argument('--images', type=int, default=400)
    a.add_argument('--per-world', type=int, default=20)
    a.add_argument('--seed', type=int, default=0)
    args = a.parse_args()
    out, rng = Path(args.out).resolve(), np.random.default_rng(args.seed)
    cfg, classes = config.station(), config.items()['classes']
    kinematics = Kinematics(xacro.process_file(
        str(Path(get_package_share_directory('rail_arm_description')) / 'urdf/rail_arm.urdf.xacro')).toxml())
    srdf = Path(get_package_share_directory('robot_manipulation')) / 'moveit_config/rail_arm.srdf'
    states = Motion._named_states(srdf.read_text())
    params = config.yaml.safe_load((srdf.parents[1] / 'config/manipulation.yaml').read_text())
    scan = [cfg['stations'][2]['x'] - cfg['rail']['home_x'] - params['camera_offset_x']] + [
        states['scan'][f'joint{i}'] for i in range(1, 7)]
    done = 0
    while done < args.images:
        n = min(args.per_world, args.images - done)
        with tempfile.TemporaryDirectory(prefix='items_') as tmp:
            sdf, labels = make_world(rng, cfg, classes, kinematics, scan, n)
            (Path(tmp) / 'w.sdf').write_text(sdf)
            images = render(Path(tmp) / 'w.sdf', n)
            for i in range(n):
                split = 'val' if (done + i) % 6 == 0 else 'train'
                for kind in ('images', 'labels'):
                    (out / kind / split).mkdir(parents=True, exist_ok=True)
                name = f'{args.seed}_{done + i:05d}'
                cv2.imwrite(str(out / 'images' / split / f'{name}.png'), images[i])
                (out / 'labels' / split / f'{name}.txt').write_text(
                    ''.join(f'{r[0]} ' + ' '.join(f'{v:.6f}' for v in r[1:]) + '\n' for r in labels[i]))
        done += n
        print(f'{done} of {args.images} images', flush=True)
    (out / 'data.yaml').write_text(
        f'path: {out}\ntrain: images/train\nval: images/val\nnames: {dict(enumerate(classes))}\n'.replace("'", ''))


if __name__ == '__main__':
    main()
