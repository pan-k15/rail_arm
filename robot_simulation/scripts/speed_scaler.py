#!/usr/bin/env python3
"""/speed_scaling (Float64, 0 to 1) in, ramped speed scaling of the joint_trajectory_controller out."""
import math

import rclpy
from control_msgs.msg import JointTrajectoryControllerState, SpeedScalingFactor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Float64

from robot_simulation.scaling import ramp


class SpeedScaler(Node):

    def __init__(self):
        super().__init__('speed_scaler')
        controller = self.declare_parameter('controller', 'joint_trajectory_controller').value
        self.joints = self.declare_parameter('joints', ['rail_joint']).value
        self.limit = self.declare_parameter('max_acceleration', [1.5]).value
        self.max_rate = self.declare_parameter('max_rate', 5.0).value
        self.min_rate = self.declare_parameter('min_rate', 0.2).value
        # s without input until the robot stops; 0 = the input may be silent
        self.timeout = self.declare_parameter('input_timeout', 0.0).value
        self.scale = self.target = 0.0 if self.timeout else 1.0
        self.heard = None
        self.v = self.a = [0.0] * len(self.joints)
        self.last, self.stamp = None, 0.0
        self.output = self.create_publisher(
            SpeedScalingFactor, f'/{controller}/speed_scaling_input',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.actual = self.create_publisher(Float64, '/speed_scaling/actual', 1)
        self.create_subscription(Float64, '/speed_scaling', self.on_target, 1)
        self.create_subscription(
            JointTrajectoryControllerState, f'/{controller}/controller_state', self.on_state, 1)
        self.create_timer(0.05, self.idle)

    def on_target(self, msg):
        self.heard = self.get_clock().now().nanoseconds * 1e-9
        # Anything that is not a number stops the robot
        self.target = min(1.0, max(0.0, msg.data)) if math.isfinite(msg.data) else 0.0

    def on_state(self, msg):
        index = {n: i for i, n in enumerate(msg.joint_names)}

        def pick(values):
            return [values[index[j]] if j in index and index[j] < len(values) and math.isfinite(values[index[j]])
                    else 0.0 for j in self.joints]
        self.stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.v, self.a = pick(msg.reference.velocities), pick(msg.reference.accelerations)
        self.step(self.stamp)

    def idle(self):
        """Without a running controller nothing moves, but the scale must still follow."""
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.stamp > 0.1:
            self.v = self.a = [0.0] * len(self.joints)
            self.step(now)

    def step(self, now):
        if self.timeout and (self.heard is None or now - self.heard > self.timeout):
            self.target = 0.0
        dt = 0.0 if self.last is None else min(0.05, max(0.0, now - self.last))
        self.last = now
        self.scale = ramp(self.scale, self.target, dt, self.v, self.a, self.limit, self.max_rate, self.min_rate)
        self.output.publish(SpeedScalingFactor(factor=self.scale))
        self.actual.publish(Float64(data=self.scale))


def main():
    rclpy.init()
    try:
        rclpy.spin(SpeedScaler())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():          # an error while ROS is already shutting down is not one
            raise


if __name__ == '__main__':
    main()
