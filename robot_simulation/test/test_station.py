"""The layout, item classes and world agree with each other, with the URDF and with the hardware parameters."""
import itertools
import math
import subprocess
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from urdf_parser_py.urdf import URDF

from robot_simulation import config, world
from robot_simulation.scaling import ramp

CFG, ITEMS = config.station(), config.items()


def package_yaml(package, name):
    return yaml.safe_load((Path(get_package_share_directory(package)) / 'config' / name).read_text())


def test_agrees_with_description_and_hardware():
    rail = package_yaml('rail_arm_description', 'rail_arm.yaml')['rail']
    hw = package_yaml('robot_arm_hardware', 'hardware.yaml')
    assert CFG['rail']['home_x'] == rail['home_x']
    assert CFG['rail']['soft_limits'] == [hw['axes']['rail_joint'][k] for k in ('lower', 'upper')]
    assert hw['homing']['min_tcp_height'] == pytest.approx(config.rim_height(CFG) + CFG['rim_clearance'])


def test_vacuum_plugin_offset_is_the_tcp():
    out = subprocess.run(['xacro', str(Path(get_package_share_directory('rail_arm_description'))
                                       / 'urdf/rail_arm.urdf.xacro')], capture_output=True, text=True, check=True)
    robot = URDF.from_xml_string(out.stdout)
    z = sum(robot.joint_map[j].origin.xyz[2] for j in robot.get_chain('link6', 'suction_tcp', links=False))
    assert f'<tcp_offset>{z:.3f}</tcp_offset>' in world.build(CFG, ITEMS)


def test_every_station_is_in_reach_of_the_rail():
    lo, hi = CFG['rail']['soft_limits']
    for s in CFG['stations'].values():
        assert lo <= s['x'] - CFG['rail']['home_x'] <= hi


@pytest.mark.parametrize('name', ITEMS['classes'])
def test_item_class(name):
    c = ITEMS['classes'][name]
    assert 0.2 <= c['mass'] <= 3.0
    assert c['tools'] and set(c['tools']) <= {'vacuum', 'gripper'}
    assert all(c['mass'] <= ITEMS['tool_payload'][t] for t in c['tools'])
    a, b, z = world.inertia(c['shape'], c['size'], c['mass'])
    assert min(a, b, z) > 0 and a + b >= z and b + z >= a and a + z >= b
    if 'vacuum' in c['tools']:
        assert c['shape'] == 'box' and min(c['size'][:2]) >= 0.06
    if 'gripper' in c['tools']:
        assert 20 <= c['grip_force'] <= 100
        assert min(c['size'][:2] if c['shape'] == 'box' else c['size'][:1]) <= 0.065


def test_layout_fits_and_does_not_overlap():
    classes = ITEMS['classes']
    discs = []
    for name, cls, (x, y, _), yaw in world.layout(CFG, classes):
        s = CFG['stations'][int(name.split('_')[1])]
        c = classes[cls]
        w, d = c['size'][:2] if c['shape'] == 'box' else (c['size'][0],) * 2
        hx = (abs(w * math.cos(yaw)) + abs(d * math.sin(yaw))) / 2
        hy = (abs(w * math.sin(yaw)) + abs(d * math.cos(yaw))) / 2
        assert abs(x - s['x']) + hx < CFG['tote']['size'][0] / 2 - 0.01
        assert abs(y - s['y']) + hy < CFG['tote']['size'][1] / 2 - 0.01
        discs.append((name, x, y, hx, hy))
    for a, b in itertools.combinations(discs, 2):
        assert abs(a[1] - b[1]) > a[3] + b[3] + 0.005 or abs(a[2] - b[2]) > a[4] + b[4] + 0.005, (a[0], b[0])
    assert len(discs) == 4 * len(CFG['layout'])


@pytest.mark.parametrize('person', [False, True])
def test_world_is_valid_sdf(tmp_path, person):
    f = tmp_path / 'world.sdf'
    f.write_text(world.build(person=person))
    out = subprocess.run(['gz', 'sdf', '-k', str(f)], capture_output=True, text=True)
    assert 'Valid' in out.stdout, out.stdout + out.stderr
    assert ('name="person"' in f.read_text()) == person


def simulate(target, scale, v, a, limit=1.5, dt=0.01):
    peak, t = 0.0, 0.0
    while scale != target and t < 10:
        n = ramp(scale, target, dt, [v], [a], [limit], 5.0, 0.2)
        peak = max(peak, abs(scale * scale * a + (n - scale) / dt * v))
        scale, t = n, t + dt
    return t, peak


def test_ramp_respects_acceleration():
    t, peak = simulate(0.0, 1.0, 1.0, 0.0)              # rail at 1 m/s: 0.67 s
    assert t == pytest.approx(0.67, abs=0.02) and peak <= 1.5 + 1e-9
    t, _ = simulate(0.0, 0.25, 1.0, 0.0)                # from 25 % speed: 0.17 s
    assert t == pytest.approx(0.17, abs=0.02)
    _, peak = simulate(0.0, 1.0, -1.0, 1.0)             # while the trajectory is braking already
    assert peak <= 1.5 + 1e-9
    assert simulate(0.0, 1.0, 0.0, 0.0)[0] <= 0.21      # nothing moves


def test_warehouse_stays_out_of_the_way():
    """Nothing of the hall in the scanner's warning field at any rail position, nor on the person's path."""
    from robot_simulation import config, warehouse
    cfg = config.station()
    lo, hi = cfg['rail']['soft_limits']
    for _, (sx, sy, _), (x, y, _), _ in warehouse.standing():
        def distance(x0, y0, x1, y1):
            return max(x - sx / 2 - x1, x0 - x - sx / 2, 0) ** 2 + max(y - sy / 2 - y1, y0 - y - sy / 2, 0) ** 2
        # The scanner sits on the carriage: at least the whole carriage travel, 0.35 m to either side
        home = cfg['rail']['home_x']
        assert distance(home + lo - 0.35, -0.3, home + hi + 0.35, 0.3) > cfg['scanner']['warning_field'] ** 2
        for px, py in cfg['person']['path']:
            assert distance(px, py, px, py) > 0.5 ** 2
    assert all(z + size[2] / 2 < 0.01 for _, size, (_, _, z), _ in warehouse.painted())


def test_two_cells():
    """Every name once, nothing of the other cell in a scanner's warning field, no robot-less topic."""
    import xml.etree.ElementTree as ET

    from robot_simulation import config, warehouse, world
    cfg, robots = config.station(), config.robots()
    root = ET.fromstring(world.build(style='two_cells')).find('world')
    names = [m.get('name') for m in root.findall('model')]
    assert len(names) == len(set(names))
    for robot in robots:
        assert f'{robot}_tote_4' in names and sum(n.startswith(f'item_{robot}_') for n in names) == 4 * 4
    topics = [t.text for t in root.iter('topic')]
    assert sorted(topics) == sorted(f'{r}/light_curtain/{s}' for r in robots for s in ('left', 'right'))
    # The scanner rides on the carriage: its field reaches this far along X in its own cell
    lo, hi = (cfg['rail']['home_x'] + v for v in cfg['rail']['soft_limits'])
    field = cfg['scanner']['warning_field'] + 0.35
    left, right = (cfg['light_curtains'][s]['x'] for s in ('left', 'right'))
    xs = sorted(r['x'] for r in robots.values())
    for a, b in zip(xs, xs[1:]):
        assert a + hi + field < b + left and b + lo - field > a + right
    for _, (sx, _, _), (x, y, _), _ in warehouse.standing(xs):
        assert abs(y) > 1.9 or all(x + sx / 2 < a + lo - field or x - sx / 2 > a + hi + field for a in xs)


def test_files_for_a_robot(tmp_path):
    import yaml

    from robot_simulation.config import for_robot
    path = tmp_path / 'a.yaml'
    path.write_text('node: {ros__parameters: {a: 1}}')
    assert for_robot(path, '') == str(path)
    with open(for_robot(path, 'arm2')) as f:
        assert yaml.safe_load(f) == {'/arm2/node': {'ros__parameters': {'a': 1}}}
