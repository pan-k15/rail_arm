"""RailPick action server: queues the jobs and moves the items one by one.

Action /rail_pick. State as JSON on /rail/status.
"""
import json
import threading
from collections import Counter

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.action import RailPick
from robot_interfaces.msg import RailHomingState
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from robot_manipulation.motion import Motion, MotionError
from robot_manipulation.robot_watch import RobotWatch
from robot_manipulation.vacuum_pick import PickError, VacuumPicker
from robot_simulation import config
from robot_tasks.jobs import Job, JobQueue, check

F = RailPick.Feedback


class RailStationPicker(Node):

    def __init__(self):
        super().__init__('rail_station_picker')
        self.cfg, self.classes = config.station(), config.items()['classes']
        self.tool = self.declare_parameter('tool', 'vacuum').value
        weights = self.declare_parameter('weights', 'models/items.pt').value
        device = self.declare_parameter('detector_device', '').value          # '' = graphics card if there is one, or cpu
        self.queue = JobQueue(list(self.cfg['stations']), self.declare_parameter('max_passes', 5).value)
        self.lock, self.wake = threading.RLock(), threading.Event()
        self.job, self.step, self.fault = None, 'IDLE', ''
        self.homed, self.speed = False, 1.0
        self.picks, self.failures, self.travel, self.last_rail = 0, Counter(), 0.0, None
        self.finished = []
        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, 'rail/status', latched)
        self.create_subscription(RailHomingState, 'rail_homing/state', self.on_homing, latched, callback_group=group)
        self.create_subscription(Float64, 'speed_scaling/actual', self.on_speed, 1, callback_group=group)
        self.motion, self.watch = Motion(self), RobotWatch(self)
        self.picker = VacuumPicker(self, self.motion, weights, self.declare_parameter('hand_eye', '').value, device)
        self.server = ActionServer(
            self, RailPick, 'rail_pick', self.execute, goal_callback=self.on_goal, callback_group=group,
            goal_service_qos_profile=QoSProfile(depth=100), result_service_qos_profile=QoSProfile(depth=100),
            handle_accepted_callback=self.on_accepted, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_service(Trigger, 'rail/clear_fault', self.on_clear, callback_group=group)
        self.create_timer(0.2, self.publish, callback_group=group)

    # ---- inputs

    def on_homing(self, msg):
        self.homed = msg.homed

    def on_speed(self, msg):
        self.speed = msg.data

    def on_clear(self, _, response):
        """By hand, after the operator has looked. The robot goes to stow; the tool has to be empty."""
        response.message = 'there is no fault'
        if self.fault:
            try:
                if self.picker.held and not self.picker.gripped:
                    self.picker.release()
                if self.picker.held:
                    raise MotionError('an item is still in the tool: switch the vacuum off first (/vacuum/set)')
                self.motion.go('stow')
                self.fault, response.message = '', 'fault cleared'
            except MotionError as e:
                response.message = str(e)
        response.success = not self.fault
        return response

    def target(self, goal):
        return goal.to_station or self.cfg['default_outbound_station']

    def on_goal(self, goal):
        reason = self.fault or check(goal.from_station, self.target(goal), goal.item_class, goal.count,
                                     list(self.cfg['stations']), self.classes, self.tool)
        if reason:
            self.get_logger().warn(f'job rejected: {reason}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_accepted(self, handle):
        g = handle.request
        job = Job(bytes(handle.goal_id.uuid).hex(), g.from_station, self.target(g), g.item_class, g.count, handle)
        with self.lock:
            self.queue.add(job)
        self.get_logger().info(f'job {job.id[:8]}: {job.count} x {job.item_class}, {job.from_station} -> {job.to_station}')
        self.wake.set()

    # ---- outputs

    def shown_state(self):
        if self.fault:
            return 'FAULT'
        if not self.homed:
            return F.HOMING
        return F.PAUSED_SAFETY if self.speed < 1e-3 and self.job else self.step

    def publish(self):
        rail = self.motion.q.get('rail_joint')
        if rail is not None:
            if self.last_rail is not None and abs(rail - self.last_rail) > 1e-3:
                self.travel += abs(rail - self.last_rail)
                self.last_rail = rail
            elif self.last_rail is None:
                self.last_rail = rail
        with self.lock:
            job, state = self.job, self.shown_state()
            waiting = list(self.queue.order)
            queues = {str(s): [self.describe(j) for j in q] for s, q in self.queue.queues.items()}
        for j, s in [(job, state)] * bool(job) + [(j, F.QUEUED if self.homed else F.HOMING) for j in waiting]:
            if j.told != (s, j.picked):                     # only changes: many waiting jobs would flood the clients
                j.told = s, j.picked
                j.handle.publish_feedback(F(state=s, picked_so_far=j.picked))
        self.status.publish(String(data=json.dumps({
            'state': state, 'fault': self.fault, 'rail_position': rail, 'homed': self.homed, 'tool': self.tool,
            'speed': self.speed, 'queues': queues, 'job': self.describe(job) if job else None, 'picks': self.picks,
            'failures': dict(self.failures), 'rail_travel': round(self.travel, 3), 'finished': self.finished[-50:]})))

    @staticmethod
    def describe(j):
        return {'id': j.id, 'from_station': j.from_station, 'to_station': j.to_station, 'item_class': j.item_class,
                'count': j.count, 'picked': j.picked}

    # ---- work

    def rail_travel(self, station):
        return abs(self.motion.q['rail_joint'] - self.picker.rail_at(self.cfg['stations'][station]['x']))

    def work(self):
        """The one worker: takes the jobs from the queue, for as long as ROS runs."""
        try:
            self.motion.wait_ready(120.0)
        except MotionError as e:
            self.fault = f'not started: {e}'
            self.get_logger().error(self.fault)
            return
        while rclpy.ok():
            if not self.homed or not len(self.queue) or self.watch.moving:
                self.wake.wait(0.2)
                self.wake.clear()
                continue
            with self.lock:
                self.job = self.queue.pop(self.rail_travel)
                self.job.done = threading.Event()
            self.job.handle.execute()
            while not self.job.done.wait(0.5) and rclpy.ok():
                pass
            with self.lock:
                self.job, self.step = None, 'IDLE' if len(self.queue) else self.step
            if not len(self.queue) and not self.fault and rclpy.ok():
                try:
                    self.motion.go('stow')
                except MotionError as e:
                    self.get_logger().error(f'to stow: {e}')
            self.step = 'IDLE'

    def execute(self, handle):
        job, message = self.job, ''
        try:
            message = self.fault and f'not started: {self.fault}'
            while job.picked < job.count and not message:
                if handle.is_cancel_requested:
                    message = 'cancelled'
                elif not rclpy.ok():
                    message = 'shutting down'
                else:
                    message = self.move_one(job)
        except Exception as e:                                   # never leave the queue hanging
            message = f'{type(e).__name__}: {e}'
            self.fault = message
        finally:
            result = RailPick.Result(picked=job.picked, message=message or f'{job.picked} moved')
            with self.lock:
                self.finished.append({**self.describe(job), 'message': result.message})
            if rclpy.ok():
                if handle.is_cancel_requested:
                    handle.canceled()
                elif job.picked == job.count:
                    handle.succeed()
                else:
                    handle.abort()
            self.get_logger().info(f'job {job.id[:8]}: {job.picked} of {job.count}, {result.message}')
            job.done.set()
        return result

    def on_step(self, step):
        self.step = step

    def move_one(self, job):
        """Move one item. Returns the reason if the job cannot go on."""
        try:
            self.picker.pick(job.from_station, job.item_class, self.on_step)
            self.picker.place(job.to_station, self.on_step)
        except (PickError, MotionError) as e:
            kind = getattr(e, 'kind', 'motion')
            self.failures[kind] += 1
            self.get_logger().error(f'{kind}: {e}')
            return self.recover(job, f'{kind}: {e}')
        job.picked += 1
        self.picks += 1
        return ''

    def recover(self, job, reason):
        """Bring the robot back to a safe state: a held item goes back to where it came from."""
        try:
            if self.picker.held:
                self.picker.place(job.from_station, self.on_step)
                reason += '; the item is back in its tote'
            self.motion.go('stow')
        except (PickError, MotionError) as e:
            self.fault = f'{reason}; then: {e}'
            self.get_logger().fatal(f'stopped, needs an operator: {self.fault}')
        return reason


def main():
    rclpy.init()
    node = RailStationPicker()
    executor = MultiThreadedExecutor(6)
    executor.add_node(node)
    threading.Thread(target=node.work, daemon=True).start()
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
