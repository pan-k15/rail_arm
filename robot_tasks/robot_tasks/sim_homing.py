"""Homing of the simulated rail, with the interface of the real one. Gazebo knows the rail position already, so this only
goes slowly to the switch end and to the start position, through the rail interlock like every rail motion."""
import threading

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.msg import RailHomingState as S
from robot_interfaces.srv import StartRailHoming
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robot_simulation import config


class SimHoming(Node):

    def __init__(self):
        super().__init__('sim_homing')
        self.speed = self.declare_parameter('speed', 0.25).value
        self.start_position = self.declare_parameter('start_position', 0.010).value
        self.end = config.station()['rail']['soft_limits'][0]
        self.rail, self.busy = None, False
        group = ReentrantCallbackGroup()
        self.state = self.create_publisher(S, '/rail_homing/state', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10, callback_group=group)
        self.client = ActionClient(
            self, FollowJointTrajectory, '/rail_interlock/follow_joint_trajectory', callback_group=group)
        self.create_service(StartRailHoming, '/rail_homing/start', self.on_start, callback_group=group)
        self.publish(S.NOT_HOMED, 'not homed')

    def on_joints(self, msg):
        if 'rail_joint' in msg.name:
            self.rail = msg.position[msg.name.index('rail_joint')]

    def publish(self, state, message):
        msg = S(state=state, homed=state == S.HOMED, message=message)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.state.publish(msg)
        self.get_logger().info(f'rail homing (simulated): {message}')

    def on_start(self, request, response):
        if not request.operator_confirmed:
            response.message = 'the operator has to confirm that the rail is clear'
        elif self.busy:
            response.message = 'homing is already running'
        elif self.rail is None or not self.client.server_is_ready():
            response.message = 'the robot is not ready yet'
        else:
            self.busy = response.accepted = True
            response.message = 'homing started'
            threading.Thread(target=self.run, daemon=True).start()
        return response

    def move(self, target, speed):
        point = JointTrajectoryPoint(positions=[target], velocities=[0.0])
        point.time_from_start = Duration(seconds=max(0.5, 1.5 * abs(target - self.rail) / speed)).to_msg()
        done, ok = threading.Event(), []

        def on_result(future):
            ok.append(future.result().result.error_code == 0)
            done.set()

        def on_accept(future):
            if future.result().accepted:
                future.result().get_result_async().add_done_callback(on_result)
            else:
                done.set()
        self.client.send_goal_async(FollowJointTrajectory.Goal(trajectory=JointTrajectory(
            joint_names=['rail_joint'], points=[point]))).add_done_callback(on_accept)
        while not done.wait(0.5):
            if not rclpy.ok():
                return False
        return bool(ok and ok[0])

    def run(self):
        try:
            for _ in range(20):                     # the interlock may still be waiting for the controller
                self.publish(S.SEEKING, 'towards the switch')
                if self.move(self.end, self.speed):
                    break
                threading.Event().wait(1.0)
            else:
                self.publish(S.FAILED, 'the rail did not move; see the rail interlock')
                return
            self.publish(S.MOVING_TO_START, 'to the start position')
            if self.move(self.start_position, 0.05):
                self.publish(S.HOMED, 'homed')
            else:
                self.publish(S.FAILED, 'the start position was not reached')
        finally:
            self.busy = False


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(3)
    executor.add_node(SimHoming())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
