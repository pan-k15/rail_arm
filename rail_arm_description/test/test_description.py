"""Checks on the expanded rail_arm.urdf.xacro: frames, limits, inertials, collision cover, hardware modes."""
import json
import math
import subprocess
from pathlib import Path

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from urdf_parser_py.urdf import URDF

PKG = Path(get_package_share_directory('rail_arm_description'))
ARM_PKG = Path(get_package_share_directory('arm_station_description'))
REPORT = json.loads((PKG / 'cad_report/report.json').read_text())


def expand(*args):
    return subprocess.run(['xacro', str(PKG / 'urdf/rail_arm.urdf.xacro'), *args], capture_output=True, text=True)


@pytest.fixture(scope='module')
def robot():
    out = expand()
    assert out.returncode == 0, out.stderr
    return URDF.from_xml_string(out.stdout)


def pose(origin):
    t = np.eye(4)
    if origin is not None:
        r, p, y = origin.rpy or (0, 0, 0)
        cr, sr, cp, sp, cy, sy = (f(a) for a in (r, p, y) for f in (math.cos, math.sin))
        t[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]
        t[:3, 3] = origin.xyz or (0, 0, 0)
    return t


def fk(robot, link, **q):
    t = np.eye(4)
    for name in robot.get_chain('world', link, links=False):
        j = robot.joint_map[name]
        t = t @ pose(j.origin)
        a = np.array(j.axis or (0, 0, 0), float)
        m = np.eye(4)
        if j.type == 'prismatic':
            m[:3, 3] = a * q.get(name, 0.0)
        elif j.type == 'revolute':
            k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            m[:3, :3] += math.sin(q.get(name, 0.0)) * k + (1 - math.cos(q.get(name, 0.0))) * k @ k
        t = t @ m
    return t


def test_tree_and_meshes(robot):
    children = [j.child for j in robot.joints]
    assert robot.get_root() == 'world' and len(set(children)) == len(children) == len(robot.links) - 1
    for link in robot.links:
        for v in link.visuals:
            if not hasattr(v.geometry, 'filename'):
                continue
            pkg, _, rel = v.geometry.filename.removeprefix('package://').partition('/')
            assert (Path(get_package_share_directory(pkg)) / rel).is_file()


def test_frames(robot):
    base = fk(robot, 'base_link')
    assert np.allclose(base[:3, 3], [0.25, 0, 0.75])
    assert np.allclose(fk(robot, 'carriage', rail_joint=2.5)[:3, 3], [2.75, 0, 0.23])
    assert np.allclose(fk(robot, 'suction_tcp')[:3, 3], [0.25, 0, 0.75 + 1.033])
    # leaning forward with joint1 = 0 goes towards the stations, +Y
    tcp = fk(robot, 'suction_tcp', joint2=math.pi / 2)[:3, 3]
    assert np.allclose(tcp, [0.25, 0.873, 0.91], atol=1e-6)
    scan = fk(robot, 'area_scanner')
    assert np.allclose(scan[:3, 3], [0.545, -0.195, 0.225])
    assert scan[0, 0] > 0.7 and scan[1, 0] < -0.7


def test_arm_yaw_is_a_parameter():
    r = URDF.from_xml_string(expand('arm_yaw:=0.0').stdout)
    assert np.allclose(fk(r, 'suction_tcp', joint2=math.pi / 2)[:3, 3], [1.123, 0, 0.91], atol=1e-6)


def test_rail_limits(robot):
    lim = robot.joint_map['rail_joint'].limit
    assert (lim.lower, lim.upper, lim.velocity) == (0, 2.5, 1.0)


def test_inertials(robot):
    c = robot.link_map['carriage'].inertial
    assert c.mass == REPORT['mass']['carriage_riser_kg']
    assert np.allclose(np.array(c.origin.xyz) * 1000, REPORT['mass']['cog_mm'])
    assert np.allclose(c.inertia.to_matrix(), REPORT['mass']['inertia_about_cog_kg_m2'])
    assert np.linalg.eigvalsh(np.array(c.inertia.to_matrix()))[0] > 0
    total = sum(k.inertial.mass for k in robot.links if k.inertial and k.name != 'rail_base')
    print(f'moving mass without payload: {total:.2f} kg')
    assert 53 < total < 57


def test_arm_macro_matches_the_urdf(robot):
    """The macro must hold exactly the links and joints of the supplied station_arm.urdf."""
    arm = URDF.from_xml_file(str(ARM_PKG / 'urdf/station_arm.urdf'))
    for name, link in arm.link_map.items():
        assert robot.link_map[name].to_xml_string() == link.to_xml_string(), name
    for name, joint in arm.joint_map.items():
        assert robot.joint_map[name].to_xml_string() == joint.to_xml_string(), name


@pytest.mark.parametrize('link, tol', [('rail_base', 0.021), ('carriage', 0.024)])
def test_collision_covers_mesh(robot, link, tol):
    """Largest distance of a mesh point outside the boxes. The rack, pinion and rail clamps are left out on purpose."""
    k = robot.link_map[link]
    boxes = list(k.collisions) + (list(robot.link_map['riser'].collisions) if link == 'carriage' else [])
    raw = (PKG / 'meshes' / Path(k.visual.geometry.filename).name).read_bytes()
    v = np.frombuffer(raw, np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), offset=84)['v']
    p = np.unique(v.reshape(-1, 3), axis=0) / 1000.0
    gap = np.min([np.linalg.norm(np.maximum(np.abs(p - b.origin.xyz) - np.array(b.geometry.size) / 2, 0), axis=1)
                  for b in boxes], axis=0)
    print(f'{link}: mesh outside the boxes by {gap.max() * 1000:.1f} mm at {p[gap.argmax()]}')
    assert gap.max() < tol


@pytest.mark.parametrize('mode, plugin, bus', [
    ('sim', 'gz_ros2_control/GazeboSimSystem', None),
    ('mock', 'robot_arm_hardware/RailArmSystem', 'mock'),
    ('real', 'robot_arm_hardware/RailArmSystem', 'template')])
def test_hardware_modes(mode, plugin, bus):
    out = expand(f'hardware:={mode}')
    assert out.returncode == 0, out.stderr
    assert f'<plugin>{plugin}</plugin>' in out.stdout
    assert ('<param name="bus">' in out.stdout) == (bus is not None)
    if bus:
        assert f'<param name="bus">{bus}</param>' in out.stdout
    ctl = out.stdout[out.stdout.index('<ros2_control'):]
    assert ctl.count('<joint name=') == 7


@pytest.mark.parametrize('arg, text', [
    ('tool:=gripper', 'parallel_gripper_description'), ('tool:=hook', 'vacuum or gripper'), ('hardware:=x', 'sim, mock or real')])
def test_bad_arguments_fail_clearly(arg, text):
    out = expand(arg)
    assert out.returncode != 0 and text in out.stderr
