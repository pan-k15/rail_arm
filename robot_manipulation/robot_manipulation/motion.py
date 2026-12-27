"""Planning with MoveIt and execution through the rail interlock."""
import math
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerManagerActivity
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, MotionPlanRequest,
                             MoveItErrorCodes, PlanningScene, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from robot_manipulation.kinematics import JOINTS, Kinematics, shape_points
from robot_manipulation.scene import box_object
from robot_simulation import config

ARM = JOINTS[1:]


class Cancelled(RuntimeError):
    """The caller asked to stop, and the robot has stopped."""


class MotionError(RuntimeError):
    """A motion that could not be planned or did not finish. The text is the reason."""


def seconds(d):
    return d.sec + d.nanosec * 1e-9


def tool_pose(x, y, z, yaw=0.0):
    """Tool pointing straight down at x, y, z."""
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    p.orientation.x, p.orientation.y = math.cos(yaw / 2), math.sin(yaw / 2)
    p.orientation.w = 0.0
    return p


def slow_down(trajectory, factor):
    """Stretch a trajectory in time. factor >= 1."""
    if factor <= 1.0:
        return trajectory
    for p in trajectory.points:
        t = seconds(p.time_from_start) * factor
        p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        p.velocities = [v / factor for v in p.velocities]
        p.accelerations = [a / factor ** 2 for a in p.accelerations]
    return trajectory


class Motion:
    """Blocking helpers. The node must be spun in another thread."""

    def __init__(self, node):
        self.node = node
        self.log = node.get_logger()
        share = Path(get_package_share_directory('robot_manipulation'))
        self.params = yaml.safe_load((share / 'config/manipulation.yaml').read_text())
        self.states = self._named_states((share / 'moveit_config/rail_arm.srdf').read_text())
        self.kinematics, self.q, self.controller_active = None, {}, False
        self.held_points, self.held_speed, self.rim = None, np.inf, config.rim_height(config.station())
        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/robot_description', self._on_urdf, latched, callback_group=group)
        node.create_subscription(JointState, '/joint_states', self._on_joints, 10, callback_group=group)
        node.create_subscription(ControllerManagerActivity, '/controller_manager/activity', self._on_activity, latched,
                                 callback_group=group)
        self.held_pub = node.create_publisher(AttachedCollisionObject, '/held_item', latched)
        self.plan_client = node.create_client(GetMotionPlan, '/plan_kinematic_path', callback_group=group)
        self.line_client = node.create_client(GetCartesianPath, '/compute_cartesian_path', callback_group=group)
        self.ik_client = node.create_client(GetPositionIK, '/compute_ik', callback_group=group)
        self.valid_client = node.create_client(GetStateValidity, '/check_state_validity', callback_group=group)
        self.scene_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene', callback_group=group)
        self.action = ActionClient(
            node, FollowJointTrajectory, '/rail_interlock/follow_joint_trajectory', callback_group=group)

    @staticmethod
    def _named_states(srdf):
        import xml.etree.ElementTree as ET
        return {s.get('name'): {j.get('name'): float(j.get('value')) for j in s.findall('joint')}
                for s in ET.fromstring(srdf).findall('group_state')}

    def _on_urdf(self, msg):
        kinematics = Kinematics(msg.data)
        kinematics.limits[:, 0] = config.station()['rail']['soft_limits']       # tighter than the URDF
        self.kinematics = kinematics

    def _on_activity(self, msg):
        self.controller_active = any(
            c.name == 'joint_trajectory_controller' and c.state.label == 'active' for c in msg.controllers)

    def _on_joints(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def wait_ready(self, timeout=60.0):
        end = time.time() + timeout
        for c in (self.plan_client, self.line_client, self.ik_client, self.scene_client):
            if not c.wait_for_service(max(0.1, end - time.time())):
                raise MotionError(f'{c.srv_name} does not answer')
        if not self.action.wait_for_server(max(0.1, end - time.time())):
            raise MotionError('the rail interlock does not answer')
        while self.kinematics is None or not self.controller_active or any(j not in self.q for j in JOINTS):
            if time.time() > end:
                raise MotionError('no robot description, joint states or active controller')
            time.sleep(0.05)

    def wait(self, future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise MotionError('no answer in time')
        return future.result()

    def call(self, client, request, timeout=15.0):
        return self.wait(client.call_async(request), timeout)

    # ---- state

    def now(self):
        return [self.q[j] for j in JOINTS]

    def state(self, q=None):
        """The robot state for a request. Without q, the current one. A diff, so held items stay attached."""
        q = np.array(q if q is not None else self.now(), float)
        # A joint resting on its limit reads a little past it at times, and MoveIt then plans nothing
        inside = np.clip(q, *self.kinematics.limits)
        q = np.where(np.abs(inside - q) < 0.003, inside, q)
        return RobotState(is_diff=True, joint_state=JointState(name=JOINTS, position=q.tolist()))

    def camera_pose(self, calibration=None):
        """World pose of the optical frame: from the hand-eye calibration if there is one, else from the CAD."""
        if calibration is None:
            return self.kinematics.fk('wrist_camera_optical_frame', self.now())[0]
        return self.kinematics.fk(calibration['link'], self.now())[0] @ np.array(calibration['camera_in_link'])

    def contacts(self):
        """What touches what right now, as text for an error message."""
        r = self.call(self.valid_client, GetStateValidity.Request(group_name='rail_arm', robot_state=self.state()))
        pairs = {(c.contact_body_1, c.contact_body_2): c for c in r.contacts}
        return ''.join(f'; in contact now: {a} and {b} at {c.position.x:.3f}, {c.position.y:.3f}, {c.position.z:.3f}, '
                       f'{1000 * abs(c.depth):.1f} mm deep' for (a, b), c in pairs.items())

    def tcp(self, q=None):
        return self.kinematics.fk('suction_tcp', q if q is not None else self.now())[0]

    # ---- planning

    def plan_joints(self, target, start=None):
        """Plan to joint values: a straight joint motion if it is free, otherwise around the obstacles."""
        names = set(target)
        group = 'rail' if names == {'rail_joint'} else 'arm' if 'rail_joint' not in names else 'rail_arm'
        request = MotionPlanRequest(group_name=group, start_state=self.state(start), num_planning_attempts=1,
                                    max_velocity_scaling_factor=0.95, max_acceleration_scaling_factor=0.9)
        request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-4, tolerance_below=1e-4, weight=1.0)
            for n, v in target.items()])]
        code = None
        for pipeline, planner, t in (('pilz', 'PTP', 2.0), ('ompl', 'RRTConnect', 3.0), ('ompl', 'RRTConnect', 5.0)):
            request.pipeline_id, request.planner_id, request.allowed_planning_time = pipeline, planner, t
            r = self.call(self.plan_client, GetMotionPlan.Request(motion_plan_request=request)).motion_plan_response
            code = r.error_code.val
            if code == MoveItErrorCodes.SUCCESS and r.trajectory.joint_trajectory.points:
                return r.trajectory.joint_trajectory
        raise MotionError(f'no plan for {group} (MoveIt error {code}){self.contacts()}')

    def seeds(self, rail):
        """Stow with the wrist as it is and turned over: the camera is then on the other side of the tool."""
        q = [self.states['stow'][j] for j in ARM]
        return [rail] + q, [rail] + q[:3] + [math.pi, -q[4], -math.pi]

    def ik(self, pose, start=None, group='arm'):
        """Joint values of the group, or None. Only collision-free solutions."""
        request = GetPositionIK.Request()
        r = request.ik_request
        r.group_name, r.robot_state, r.avoid_collisions = group, self.state(start), True
        r.pose_stamped.header.frame_id, r.pose_stamped.pose = 'world', pose
        r.timeout = Duration(nanosec=200_000_000)
        answer = self.call(self.ik_client, request)
        if answer.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        q = dict(zip(answer.solution.joint_state.name, answer.solution.joint_state.position))
        return {n: q[n] for n in (ARM if group == 'arm' else JOINTS)}

    def pose_above(self, x, y, z, yaw, least_height):
        """Rail and arm for the tool pointing down at a point above the totes, square to it if possible.

        Raises MotionError with the reason if there is no such pose.
        """
        if not all(math.isfinite(v) for v in (x, y, z, yaw)):
            raise MotionError('the point is not a number')
        if z < least_height:
            raise MotionError(f'the tool has to stay at {least_height:.2f} m or higher; to reach into a tote, use a pick job')
        rail_cfg = config.station()['rail']
        lo, hi = rail_cfg['soft_limits']
        for offset in self.params['rail_offsets']:
            rail = min(hi, max(lo, x - rail_cfg['home_x'] + offset))
            for seed in self.seeds(rail):
                arm = self.ik(tool_pose(x, y, z, yaw), seed)
                if arm is not None:
                    return {'rail_joint': rail, **arm}
        raise MotionError(f'{x:.3f}, {y:.3f}, {z:.3f} is out of reach, or something is in the way')

    def line(self, poses, start=None, speed=None):
        """Straight tool path with the arm. Returns the trajectory and the share of the path that is possible."""
        request = GetCartesianPath.Request()
        request.header.frame_id, request.group_name, request.link_name = 'world', 'arm', 'suction_tcp'
        request.start_state, request.waypoints = self.state(start), poses
        request.max_step, request.avoid_collisions = 0.005, True
        request.revolute_jump_threshold = 0.3
        request.max_velocity_scaling_factor, request.max_acceleration_scaling_factor = 0.9, 0.9
        r = self.call(self.line_client, request)
        t = r.solution.joint_trajectory
        if t.points:
            self.limit_speed(t, speed or self.params['tote_speed'], start)
        return t, r.fraction

    def limit_speed(self, trajectory, speed, start=None):
        """Stretch the trajectory so the tool never goes faster than speed relative to the carriage, nor faster than
        tote_speed where it is below the rims, nor faster than the held item allows."""
        q = np.tile(start if start is not None else self.now(), (len(trajectory.points), 1)).astype(float)
        for i, n in enumerate(trajectory.joint_names):
            q[:, JOINTS.index(n)] = [p.positions[i] for p in trajectory.points]
        if len(q) < 2:
            return trajectory
        below = self.kinematics.lowest(q, self.held_points) < self.rim
        q[:, 0] = 0.0
        x = self.kinematics.fk('suction_tcp', q)[:, :3, 3]
        t = np.array([seconds(p.time_from_start) for p in trajectory.points])
        v = np.linalg.norm(np.diff(x, axis=0), axis=1) / np.maximum(np.diff(t), 1e-6)
        limit = np.where(below[1:] | below[:-1], self.params['tote_speed'], np.inf)
        return slow_down(trajectory, float((v / np.minimum(limit, min(speed, self.held_speed))).max()))

    # ---- execution

    def execute(self, trajectory, cancelled=lambda: False):
        """Returns when the motion is over. cancelled: asked all the time; when it says so, the robot brakes."""
        if len(trajectory.points) < 2:
            return
        trajectory.header.stamp.sec = trajectory.header.stamp.nanosec = 0
        handle = self.wait(self.action.send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory)), 10.0)
        if not handle.accepted:
            raise MotionError('refused by the rail interlock')
        # No limit on the duration: a safety pause may last as long as it has to
        done = threading.Event()
        future = handle.get_result_async()
        future.add_done_callback(lambda _: done.set())
        stopping = False
        while not done.wait(0.05):
            if not rclpy.ok():
                raise MotionError('ROS is shutting down')
            if cancelled() and not stopping:
                stopping = True
                handle.cancel_goal_async()
        result = future.result().result
        if stopping and result.error_code != result.SUCCESSFUL or future.result().status == GoalStatus.STATUS_CANCELED:
            raise Cancelled('cancelled')
        if result.error_code != result.SUCCESSFUL:
            raise MotionError(f'motion failed ({result.error_code}): {result.error_string}')

    def go(self, target, speed=None):
        """To a named state or joint values."""
        target = self.states[target] if isinstance(target, str) else target
        if all(abs(self.q[n] - v) < 1e-3 for n, v in target.items()):
            return
        t = self.plan_joints(target)
        self.execute(self.limit_speed(t, speed or self.params['tcp_speed']))

    def go_line(self, poses, speed=None, least=1.0):
        """Along a straight tool path. least: smallest share of the path that is good enough."""
        t, share = self.line(poses, speed=speed)
        if share < least - 1e-6:
            raise MotionError(f'only {share:.0%} of the straight path is free{self.contacts()}')
        self.execute(t)
        return share

    # ---- held item

    def hold(self, size, gap=0.0, speed=np.inf, play=0.004):
        """Attach a box of this size (x, y, z in the tool frame) under the cups, for MoveIt and for the interlock.

        MoveIt gets it smaller by play, because the item still stands on the floor and next to others.
        """
        self.held_speed = speed
        self.held_points = ('suction_tcp', shape_points('box', size) + [0, 0, gap + size[2] / 2])
        small = (size[0] - 2 * play, size[1] - 2 * play, size[2] - play)
        self._apply(self._held_item(size, gap), self._held_item(small, gap))

    @staticmethod
    def _held_item(size, gap):
        item = AttachedCollisionObject(link_name='suction_tcp', touch_links=['suction_cups', 'gripper_link', 'flange'])
        item.object = box_object('held_item', [((0, 0, gap + size[2] / 2), size)], 'suction_tcp')
        return item

    def drop(self):
        self.held_points, self.held_speed = None, np.inf
        item = AttachedCollisionObject(link_name='suction_tcp')
        item.object = CollisionObject(id='held_item', operation=CollisionObject.REMOVE)
        self._apply(item, item)

    def obstacles(self, name, boxes):
        """Replace a named object of the planning scene. No boxes: remove it."""
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [
            box_object(name, boxes) if boxes else CollisionObject(id=name, operation=CollisionObject.REMOVE)]
        self.call(self.scene_client, ApplyPlanningScene.Request(scene=scene))

    def _apply(self, full, item):
        self.held_pub.publish(full)
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [item]
        if item.object.operation == CollisionObject.REMOVE:
            # MoveIt puts a detached item back into the world
            scene.world.collision_objects = [CollisionObject(id='held_item', operation=CollisionObject.REMOVE)]
        self.call(self.scene_client, ApplyPlanningScene.Request(scene=scene))
