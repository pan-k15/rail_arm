"""Scanner fields, light curtains and e-stop in, /speed_scaling out. The most restrictive input wins.

This logic is for simulation and testing. It does not replace safety-rated hardware.

Services: /safety/estop (Trigger), /safety/reset (Trigger, by hand after an e-stop). State as JSON on /safety/state.
"""
import json
import math
import threading
import time

import numpy as np
import rclpy
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.msg import RailHomingState
from ros_gz_interfaces.srv import ControlWorld
from sensor_msgs.msg import JointState, LaserScan, PointCloud2
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from robot_manipulation.kinematics import Kinematics
from robot_simulation import config
from robot_tasks.safety import SpeedLimit, nearest, structure


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class SafetyMonitor(Node):

    def __init__(self):
        super().__init__('safety_monitor')
        cfg = config.station()
        self.cfg, self.fields, self.areas = cfg, cfg['scanner'], structure(cfg)
        self.hardware = self.declare_parameter('hardware', 'sim').value
        self.stale = self.declare_parameter('stale_after', 0.2).value
        self.margin = self.declare_parameter('mask_margin', 0.05).value
        self.break_margin = self.declare_parameter('curtain_break_margin', 0.05).value
        self.limit = SpeedLimit(self.declare_parameter('clear_time', 1.0).value)
        posts = cfg['light_curtain_posts']
        self.span = posts['receiver_y'] - posts['emitter_y'] - posts['size'] - 0.005
        self.kinematics, self.homed, self.last = None, False, None
        self.rail, self.seen = [], {'scanner': None, **{f'light curtain {s}': None for s in cfg['light_curtains']}}
        # E-stop services and the calls they make: a node of its own, so they never hold up the scanner
        self.commands = commands = rclpy.create_node(
            'safety_commands', namespace=self.get_namespace(), use_global_arguments=False)
        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(Float64, 'speed_scaling', 1)
        self.state = self.create_publisher(String, 'safety/state', latched)
        self.create_subscription(String, 'robot_description', self.on_urdf, latched)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.create_subscription(RailHomingState, 'rail_homing/state', self.on_homing, latched)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 5)
        for side in cfg['light_curtains']:
            self.create_subscription(
                PointCloud2, f'light_curtain/{side}', lambda m, s=side: self.on_curtain(f'light curtain {s}', m), 5)
        commands.create_service(Trigger, 'safety/estop', self.on_estop, callback_group=group)
        commands.create_service(Trigger, 'safety/reset', self.on_reset, callback_group=group)
        # Several robots in one simulation: hold this one instead of pausing the world
        self.pause_world = self.declare_parameter('pause_world', True).value
        self.actual = math.nan
        commands.create_subscription(Float64, 'speed_scaling/actual', self.on_actual, 1, callback_group=group)
        self.world = commands.create_client(ControlWorld, '/world/rail_station/control', callback_group=group)
        self.component = commands.create_client(
            SetHardwareComponentState, 'controller_manager/set_hardware_component_state', callback_group=group)
        self.switch = commands.create_client(SwitchController, 'controller_manager/switch_controller', callback_group=group)
        self.create_timer(0.02, self.update)
        self.get_logger().warn('for simulation and testing only: this does not replace safety-rated hardware')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_urdf(self, msg):
        self.kinematics = Kinematics(msg.data)

    def on_joints(self, msg):
        if 'rail_joint' in msg.name:
            self.rail.append((seconds(msg.header.stamp), msg.position[msg.name.index('rail_joint')]))
            del self.rail[:-100]

    def on_homing(self, msg):
        if msg.homed != self.homed:
            self.get_logger().info('rail homed: scanner mask active' if msg.homed else 'rail not homed')
        self.homed = msg.homed

    def on_scan(self, msg):
        if self.kinematics is None or not self.rail:
            return
        t = np.array(self.rail)
        rail = np.interp(seconds(msg.header.stamp), t[:, 0], t[:, 1])
        angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        near = nearest(msg.ranges, angles, self.kinematics.fk('area_scanner', [rail] + [0.0] * 6)[0], self.areas,
                       self.margin)
        f = self.fields
        self.seen['scanner'] = (seconds(msg.header.stamp), 0.0 if near < f['protective_field'] else
                                f['warning_speed'] if near < f['warning_field'] else 1.0, near)

    def on_curtain(self, name, msg):
        offsets = {f.name: f.offset for f in msg.fields}
        raw = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
        x, y = (raw[:, offsets[k]:offsets[k] + 4].copy().view('<f4').ravel() for k in 'xy')
        # Distance towards the receiver post. Every beam has to reach it.
        reach = np.hypot(x, y)
        whole = len(reach) > 0 and bool((np.nan_to_num(reach, nan=0.0, posinf=0.0) > self.span - self.break_margin).all())
        self.seen[name] = (seconds(msg.header.stamp), 1.0 if whole else 0.0, float(np.nanmin(reach)) if len(reach) else 0.0)

    def update(self):
        now, demands = self.now(), {'': 1.0}
        for name, last in self.seen.items():
            if name == 'scanner' and not self.homed:
                demands['rail not homed'] = self.fields['warning_speed']
                continue
            if last is None or now - last[0] > self.stale:
                demands[f'{name}: no data'] = 0.0
            elif name == 'scanner' and last[1] < 1.0:
                demands['protective field' if last[1] == 0 else 'warning field'] = last[1]
            elif last[1] < 1.0:
                demands[f'{name} broken'] = last[1]
        scale, reason = self.limit.update(now, demands)
        self.output.publish(Float64(data=float(scale)))
        if (scale, reason) != self.last:
            self.last = scale, reason
            self.get_logger().info(f'speed {scale:.0%}' + (f': {reason}' if reason else ''))
            self.tell(scale, reason)

    def tell(self, scale, reason):
        self.state.publish(String(data=json.dumps({'speed': scale, 'reason': reason, 'estop': self.limit.estop})))

    # ---- e-stop

    def call(self, client, request, timeout=5.0):
        """True if the service answered and agreed."""
        if not client.wait_for_service(1.0):
            return False
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return False
        r = future.result()
        return bool(getattr(r, 'ok', getattr(r, 'success', False)))

    def on_actual(self, msg):
        self.actual = msg.data

    def hold(self):
        """True as soon as the controller stands still. update() keeps the speed at 0 until the reset."""
        end = time.monotonic() + 3.0
        while not self.actual < 1e-3 and time.monotonic() < end:
            time.sleep(0.01)
        return self.actual < 1e-3

    def pause(self, on):
        if not self.pause_world:
            return self.hold() if on else True
        request = ControlWorld.Request()
        request.world_control.pause = on
        return self.call(self.world, request)

    def activate(self, on):
        """Hardware: the brakes engage when the component is deactivated."""
        controller = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        (controller.activate_controllers if on else controller.deactivate_controllers).append('joint_trajectory_controller')
        component = SetHardwareComponentState.Request(name='rail_arm')
        component.target_state.label = 'active' if on else 'inactive'
        steps = [(self.switch, controller), (self.component, component)]
        return all([self.call(*s) for s in (reversed(steps) if on else steps)])

    def on_estop(self, _, response):
        self.limit.estop = True
        self.output.publish(Float64(data=0.0))
        # Not left to update(): its timer stands still while the simulation is paused
        self.last = None
        self.tell(0.0, 'e-stop')
        ok = self.pause(True) if self.hardware == 'sim' else self.activate(False)
        what = 'brakes on' if self.hardware != 'sim' else 'simulation paused' if self.pause_world else 'robot held at speed 0'
        response.success = ok
        response.message = f'e-stop: {what}' if ok else f'e-stop: speed is 0, but NOT {what}'
        self.get_logger().error(response.message)
        return response

    def on_reset(self, _, response):
        if not self.limit.estop:
            response.success, response.message = True, 'there is no e-stop to reset'
            return response
        ok = self.pause(False) if self.hardware == 'sim' else self.activate(True)
        if ok:
            self.limit.estop = False
        response.success = ok
        response.message = 'e-stop reset' if ok else 'the robot did not come back; the e-stop stays'
        self.get_logger().warn(response.message)
        return response


def main():
    rclpy.init()
    monitor, executor = SafetyMonitor(), MultiThreadedExecutor(2)
    executor.add_node(monitor.commands)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        rclpy.spin(monitor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
