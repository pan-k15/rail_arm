#!/usr/bin/env python3
"""The only way to the trajectory controller: checks each trajectory against the rail rule and passes it on.

Action /rail_interlock/follow_joint_trajectory. /held_item (AttachedCollisionObject, latched) tells what the tool holds.
"""
import threading

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerManagerActivity
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

from robot_manipulation.interlock import check
from robot_manipulation.kinematics import JOINTS, Kinematics, shape_points
from robot_simulation import config
from tf_transformations import quaternion_matrix


class RailInterlock(Node):

    def __init__(self):
        super().__init__('rail_interlock')
        cfg = config.station()
        self.min_height = config.rim_height(cfg) + cfg['rim_clearance']
        controller = self.declare_parameter('controller', 'joint_trajectory_controller').value
        self.kinematics, self.q, self.held, self.busy = None, {}, None, False
        self.controller, self.active = controller, False
        self.lock = threading.Lock()
        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/robot_description', self.on_urdf, latched)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(AttachedCollisionObject, '/held_item', self.on_held, latched)
        self.create_subscription(ControllerManagerActivity, '/controller_manager/activity', self.on_activity, latched)
        self.client = ActionClient(
            self, FollowJointTrajectory, f'/{controller}/follow_joint_trajectory', callback_group=group)
        self.server = ActionServer(
            self, FollowJointTrajectory, '/rail_interlock/follow_joint_trajectory', self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)

    def on_urdf(self, msg):
        self.kinematics = Kinematics(msg.data)

    def on_activity(self, msg):
        self.active = any(c.name == self.controller and c.state.label == 'active' for c in msg.controllers)

    def on_joints(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def on_held(self, msg):
        if msg.object.operation == CollisionObject.REMOVE:
            self.held = None
            return
        points = []
        for shape, pose in zip(msg.object.primitives, msg.object.primitive_poses):
            if shape.type == SolidPrimitive.BOX:
                p = shape_points('box', shape.dimensions)
            else:
                p = shape_points('cylinder', (shape.dimensions[1], shape.dimensions[0]))
            o, x = pose.orientation, pose.position
            p = p @ quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3].T + [x.x, x.y, x.z]
            points.append(p)
        o, x = msg.object.pose.orientation, msg.object.pose.position
        points = np.vstack(points) @ quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3].T + [x.x, x.y, x.z]
        self.held = (msg.link_name, points)

    def refuse(self, reason):
        self.get_logger().error(f'refused: {reason}')
        return GoalResponse.REJECT

    def on_goal(self, goal):
        if self.kinematics is None or any(j not in self.q for j in JOINTS):
            return self.refuse('robot description or joint states are missing')
        if not self.active or not self.client.server_is_ready():
            return self.refuse('the trajectory controller is not active')
        t = goal.trajectory
        if any(len(p.positions) != len(t.joint_names) for p in t.points):
            return self.refuse('a point has the wrong number of positions')
        reason = check(self.kinematics, t.joint_names, [p.positions for p in t.points], [self.q[j] for j in JOINTS],
                       self.held, self.min_height)
        if reason:
            return self.refuse(reason)
        with self.lock:
            if self.busy:
                return self.refuse('another motion is still running')
            self.busy = True
        return GoalResponse.ACCEPT

    def execute(self, handle):
        result = FollowJointTrajectory.Result()
        try:
            inner = self.forward(handle.request)
            if inner is None:
                result.error_code = result.INVALID_GOAL
                result.error_string = 'the controller did not accept the trajectory'
                handle.abort()
                return result
            done, cancelling = threading.Event(), False
            future = inner.get_result_async()
            future.add_done_callback(lambda _: done.set())
            while not done.wait(0.02):
                if not rclpy.ok():
                    return result
                if handle.is_cancel_requested and not cancelling:
                    cancelling = True
                    inner.cancel_goal_async()
            result = future.result().result
            if handle.is_cancel_requested:
                handle.canceled()
            elif result.error_code == result.SUCCESSFUL:
                handle.succeed()
            else:
                handle.abort()
            return result
        finally:
            self.busy = False

    def forward(self, goal, timeout=5.0):
        """Send the goal to the controller. None if it is not accepted in time; a late acceptance is cancelled."""
        answered, late = threading.Event(), threading.Event()

        def on_answer(future):
            answered.set()
            if late.is_set() and future.result().accepted:
                future.result().cancel_goal_async()
        future = self.client.send_goal_async(goal)
        future.add_done_callback(on_answer)
        if not answered.wait(timeout):
            late.set()
            if not future.done():
                return None
        return future.result() if future.result().accepted else None


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(5)
    executor.add_node(RailInterlock())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise


if __name__ == '__main__':
    main()
