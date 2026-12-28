"""Build the Gazebo world from rail_station.yaml and items.yaml."""
import copy
import math
import sys

from robot_simulation import config, warehouse

GREY, STEEL, YELLOW = (0.55, 0.57, 0.6), (0.67, 0.7, 0.73), (0.96, 0.77, 0.0)
BLUE, RED = (0.24, 0.5, 0.77), (0.78, 0.06, 0.18)


def geometry(shape, size):
    if shape == 'cylinder':
        return f'<cylinder><radius>{size[0] / 2}</radius><length>{size[1]}</length></cylinder>'
    return f'<box><size>{size[0]} {size[1]} {size[2]}</size></box>'


def part(name, shape, size, xyz, color, collide=True, mu=None):
    pose = f'<pose>{xyz[0]:.6g} {xyz[1]:.6g} {xyz[2]:.6g} 0 0 0</pose><geometry>{geometry(shape, size)}</geometry>'
    rgb = ' '.join(map(str, color)) + ' 1'
    out = f'<visual name="{name}_visual">{pose}<material><ambient>{rgb}</ambient><diffuse>{rgb}</diffuse></material></visual>'
    if collide:
        friction = f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>' if mu else ''
        out += f'<collision name="{name}">{pose}{friction}</collision>'
    return out


def static(name, xyz, body):
    return (f'<model name="{name}"><static>true</static><pose>{xyz[0]} {xyz[1]} {xyz[2]} 0 0 0</pose>'
            f'<link name="link">{body}</link></model>\n')


def inertia(shape, size, m):
    if shape == 'cylinder':
        r, h = size[0] / 2, size[1]
        return (m * (3 * r * r + h * h) / 12,) * 2 + (m * r * r / 2,)
    x, y, z = size
    return m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12


def item_height(c):
    return c['size'][-1]


def item_sdf(name, c, xyz, yaw):
    """One item. xyz is the centre of its underside. Names must start with item_: the vacuum tool looks for that."""
    ixx, iyy, izz = inertia(c['shape'], c['size'], c['mass'])
    z = xyz[2] + item_height(c) / 2
    return (f'<model name="{name}"><pose>{xyz[0]:.6g} {xyz[1]:.6g} {z:.6g} 0 0 {yaw:.6g}</pose><link name="link">'
            f'<inertial><mass>{c["mass"]}</mass><inertia><ixx>{ixx:.4e}</ixx><iyy>{iyy:.4e}</iyy><izz>{izz:.4e}</izz>'
            '<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
            + part('body', c['shape'], c['size'], (0, 0, 0), c['color'], mu=0.6) + '</link></model>\n')


def layout(cfg, classes):
    """Name, class, position and yaw of every item. Even stations are mirrored along X."""
    floor = cfg['stand']['top'] + cfg['tote']['wall']
    for s, tote in cfg['stations'].items():
        for i, (cls, x, y, yaw) in enumerate(cfg['layout']):
            x = -x if s % 2 == 0 else x
            yield f'item_{s}_{i}_{cls}', cls, (tote['x'] + x, tote['y'] + y, floor + 0.001), math.radians(yaw)


def station_sdf(cfg, s):
    x0, y0 = cfg['stations'][s]['x'], cfg['stations'][s]['y']
    (sx, sy), top, leg = cfg['stand']['size'], cfg['stand']['top'], cfg['stand']['leg']
    legs = ''.join(
        part(f'leg{i}{j}', 'box', (leg, leg, top - 0.02), (i * (sx - leg) / 2, j * (sy - leg) / 2, (top - 0.02) / 2), STEEL)
        for i in (-1, 1) for j in (-1, 1))
    stand = static(f'stand_{s}', (x0, y0, 0), legs + part('top', 'box', (sx, sy, 0.02), (0, 0, top - 0.01), STEEL))
    (tx, ty, tz), w = cfg['tote']['size'], cfg['tote']['wall']
    tote = part('floor', 'box', (tx, ty, w), (0, 0, w / 2), BLUE)
    for i in (-1, 1):
        tote += part(f'end{i}', 'box', (w, ty, tz), (i * (tx - w) / 2, 0, tz / 2), BLUE)
        tote += part(f'side{i}', 'box', (tx, w, tz), (0, i * (ty - w) / 2, tz / 2), BLUE)
    return stand + static(f'tote_{s}', (x0, y0, top), tote)


def curtain_sdf(cfg, side):
    """Two posts and a vertical fan of beams from the emitter post to the receiver post."""
    c, x = cfg['light_curtain_posts'], cfg['light_curtains'][side]['x']
    post = (c['size'], c['size'], c['height'])
    y0, y1 = c['emitter_y'], c['receiver_y']
    length = y1 - y0 - c['size']
    angle = math.atan2(c['height'] - c['beam_height'] - 0.05, length)
    lidar = (f'<sensor name="beams" type="gpu_lidar"><pose>0 {c["size"] / 2 + 0.005} {c["beam_height"]} 0 0 {math.pi / 2}</pose>'
             f'<topic>light_curtain/{side}</topic><gz_frame_id>light_curtain_{side}</gz_frame_id><update_rate>25</update_rate>'
             '<always_on>1</always_on><lidar><scan>'
             '<horizontal><samples>1</samples><min_angle>0</min_angle><max_angle>0</max_angle></horizontal>'
             f'<vertical><samples>32</samples><min_angle>{-angle:.5f}</min_angle><max_angle>{angle:.5f}</max_angle></vertical>'
             '</scan><range><min>0.02</min><max>3.0</max></range></lidar></sensor>')
    body = part('post', 'box', post, (0, 0, c['height'] / 2), YELLOW)
    return (static(f'light_curtain_{side}_emitter', (x, y0, 0), body + lidar)
            + static(f'light_curtain_{side}_receiver', (x, y1, 0), body))


def person_sdf(cfg):
    p = cfg['person']
    body = (part('leg_l', 'cylinder', (0.13, 0.85), (0.1, 0, 0.425), (0.15, 0.2, 0.35), False)
            + part('leg_r', 'cylinder', (0.13, 0.85), (-0.1, 0, 0.425), (0.15, 0.2, 0.35), False)
            + part('torso', 'box', (0.42, 0.24, 0.6), (0, 0, 1.15), (0.95, 0.5, 0.1), False)
            + part('head', 'cylinder', (0.18, 0.25), (0, 0, 1.6), (0.85, 0.65, 0.5), False))
    path = ''.join(f'<waypoint>{x} {y}</waypoint>' for x, y in p['path'])
    return (f'<model name="person"><pose>{p["path"][0][0]} {p["path"][0][1]} 0 0 0 0</pose><link name="link">'
            f'<gravity>false</gravity>{body}</link>'
            '<plugin filename="rail_arm_gz_plugins" name="robot_simulation::WalkingPerson">'
            f'<speed>{p["speed"]}</speed><pause>{p["pause"]}</pause>{path}</plugin></model>\n')


def warehouse_sdf(cells):
    parts = warehouse.painted(cells) + warehouse.standing(cells)
    return static('warehouse', (0, 0, 0), ''.join(
        part(f'p{i}', *p, collide=False) for i, p in enumerate(parts)))


def vacuum_sdf(robot):
    return (f'<plugin filename="rail_arm_gz_plugins" name="robot_simulation::VacuumTool"><robot>{robot}</robot>'
            f'<model>{robot or "rail_arm"}</model><parent_link>link6</parent_link><tcp_offset>0.173</tcp_offset>'
            '<reach>0.005</reach><min_patch>0.06</min_patch></plugin>\n')


def few_items(cfg, classes):
    """The first item of every class that the vacuum tool can pick. Every loose item costs much computing time."""
    seen = set()
    return [i for i in cfg['layout'] if 'vacuum' in classes[i[0]]['tools'] and not (i[0] in seen or seen.add(i[0]))]


def cell_sdf(cfg, classes, items, robot='', x=0.0):
    """Stations, light curtains, e-stops and items of one robot, moved by x, with the robot's name in all names."""
    cfg = copy.deepcopy(cfg)
    if robot:
        cfg['layout'] = few_items(cfg, classes)
    for thing in [*cfg['stations'].values(), *cfg['light_curtains'].values(), *cfg['estops'].values()]:
        thing['x'] += x
    out = [station_sdf(cfg, s) for s in cfg['stations']]
    out += [curtain_sdf(cfg, side) for side in cfg['light_curtains']]
    for side, e in cfg['estops'].items():
        out.append(static(f'estop_{side}', (e['x'], e['y'], 0),
                          part('post', 'cylinder', (0.048, 0.93), (0, 0, 0.465), STEEL)
                          + part('box', 'box', (0.072, 0.072, 0.048), (0, 0, 0.954), YELLOW)
                          + part('button', 'cylinder', (0.04, 0.032), (0, 0, 0.994), RED)))
    text = ''.join(out)
    if robot:
        text = text.replace('<model name="', f'<model name="{robot}_').replace('<topic>', f'<topic>{robot}/')
    if items:
        text += ''.join(item_sdf(n.replace('item_', f'item_{robot}_', 1) if robot else n, classes[c], xyz, yaw)
                        for n, c, xyz, yaw in layout(cfg, classes))
    return text


def build(cfg=None, item_cfg=None, person=False, items=True, style='station'):
    cfg, classes = cfg or config.station(), (item_cfg or config.items())['classes']
    cells = {name: r['x'] for name, r in config.robots().items()} if style == 'two_cells' else {'': 0.0}
    ground = 14 + 2 * max(cells.values())
    out = ['''<?xml version="1.0"?>
<sdf version="1.10"><world name="rail_station">
<physics name="step" type="dart"><max_step_size>STEP</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><ambient>0.6 0.6 0.6 1</ambient><background>0.8 0.85 0.9 1</background><shadows>false</shadows></scene>
<light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><diffuse>0.7 0.7 0.7 1</diffuse><direction>-0.3 0.4 -0.9</direction></light>
''']
    out += [vacuum_sdf(robot) for robot in cells]
    if style == 'two_cells':
        out.append('<plugin filename="rail_arm_gz_plugins" name="robot_simulation::SlowClock"/>\n')
    out.append(static('floor', (0, 0, 0),
                      '<collision name="c"><geometry><plane><normal>0 0 1</normal></plane></geometry></collision>'
                      f'<visual name="v"><geometry><plane><normal>0 0 1</normal><size>{ground} {ground}</size></plane></geometry>'
                      '<material><diffuse>0.7 0.7 0.68 1</diffuse><ambient>0.7 0.7 0.68 1</ambient></material></visual>'))
    out += [cell_sdf(cfg, classes, items, robot, x) for robot, x in cells.items()]
    if style != 'station':
        out.append(warehouse_sdf(list(cells.values())))
    if person:
        out.append(person_sdf(cfg))
    # Two robots: one step per controller cycle, or it is too slow to watch
    out[0] = out[0].replace('STEP', '0.004' if style == 'two_cells' else '0.002')
    return ''.join(out) + '</world></sdf>\n'


if __name__ == '__main__':
    sys.stdout.write(build(person='--person' in sys.argv))
