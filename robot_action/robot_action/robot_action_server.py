"""Action /robot/move (MoveRobot): rail and arm to a named pose or the tool to a point above the totes.

One movement at a time, not while the job server works, and through the rail interlock like every motion.
/robot/moving (Bool, latched) keeps the job server from starting a job meanwhile.
"""
import threading

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from robot_interfaces.action import MoveRobot
from std_msgs.msg import Bool

from robot_manipulation.kinematics import JOINTS
from robot_manipulation.motion import Cancelled, Motion, MotionError, slow_down
from robot_manipulation.robot_watch import LATCHED, RobotWatch, busy_reason
from robot_simulation import config


def check(goal, named_poses):
    """None if the request makes sense, otherwise the reason."""
    if goal.named_pose and goal.named_pose not in named_poses:
        return f'unknown pose {goal.named_pose!r} (known: {", ".join(sorted(named_poses))})'
    if not 0.0 <= goal.speed <= 1.0:
        return 'speed has to be between 0 and 1'
    return None


def progress(start, target, now):
    """Share of the way to the target, by the joint that has the furthest to go."""
    way = np.abs(np.subtract(target, start))
    if way.max() < 1e-6:
        return 1.0
    i = int(way.argmax())
    return float(np.clip(1 - abs(target[i] - now[i]) / way[i], 0.0, 1.0))


class RobotActionServer(Node):

    def __init__(self):
        super().__init__('robot_action_server')
        group = ReentrantCallbackGroup()
        cfg = config.station()
        self.least_height = config.rim_height(cfg) + cfg['rim_clearance'] + 0.01
        self.motion, self.watch = Motion(self), RobotWatch(self, group)
        self.lock, self.busy = threading.Lock(), False
        self.moving = self.create_publisher(Bool, '/robot/moving', LATCHED)
        self.moving.publish(Bool(data=False))
        self.server = ActionServer(self, MoveRobot, '/robot/move', self.execute, goal_callback=self.on_goal,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)

    def on_goal(self, goal):
        reason = check(goal, self.motion.states)
        with self.lock:
            if not reason:
                reason = 'another movement is running' if self.busy else self.watch.busy_reason()
            if reason:
                self.get_logger().warn(f'refused: {reason}')
                return GoalResponse.REJECT
            self.busy = True
        self.moving.publish(Bool(data=True))
        return GoalResponse.ACCEPT

    def execute(self, handle):
        result, over = MoveRobot.Result(), threading.Event()
        try:
            self.move(handle, over)
            result.success, result.message = True, 'arrived'
            handle.succeed()
        except Cancelled:
            result.message = 'cancelled, the robot stands still'
            handle.canceled()
        except Exception as e:                      # always give an answer
            result.message = str(e) if isinstance(e, MotionError) else f'{type(e).__name__}: {e}'
            if rclpy.ok():
                handle.abort()
        finally:
            over.set()
            self.busy = False
            if rclpy.ok():
                self.moving.publish(Bool(data=False))
        self.get_logger().info(f'{handle.request.named_pose or "point"}: {result.message}')
        return result

    def move(self, handle, over):
        goal, motion = handle.request, self.motion
        motion.wait_ready(5.0)
        if goal.named_pose:
            target = motion.states[goal.named_pose]
        else:
            target = motion.pose_above(goal.tool.x, goal.tool.y, goal.tool.z, goal.yaw, self.least_height)
        start = motion.now()
        end = [target.get(j, q) for j, q in zip(JOINTS, start)]
        if np.abs(np.subtract(end, start)).max() < 1e-3:
            return
        trajectory = motion.limit_speed(motion.plan_joints(target), motion.params['tcp_speed'])
        if goal.speed:
            slow_down(trajectory, 1.0 / goal.speed)
        if handle.is_cancel_requested:
            raise Cancelled
        # A job may have started at the same moment as this movement
        reason = busy_reason(self.watch.homed, self.watch.status, False)
        if reason:
            raise MotionError(reason)

        def report():
            while not over.wait(0.2) and rclpy.ok():
                q, feedback = motion.now(), MoveRobot.Feedback()
                feedback.progress, feedback.rail_position = progress(start, end, q), q[0]
                feedback.tool.x, feedback.tool.y, feedback.tool.z = map(float, motion.tcp(q)[:3, 3])
                handle.publish_feedback(feedback)
        reporter = threading.Thread(target=report, daemon=True)
        reporter.start()
        try:
            motion.execute(trajectory, lambda: handle.is_cancel_requested)
        finally:
            over.set()
            reporter.join()


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(4)
    executor.add_node(RobotActionServer())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
