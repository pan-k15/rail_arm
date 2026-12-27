#!/usr/bin/env python3
"""ROS side of the simulated vacuum tool: SetBool service in, VacuumState out."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_interfaces.msg import VacuumState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


class VacuumSim(Node):

    def __init__(self):
        super().__init__('vacuum_sim')
        self.grip = self.declare_parameter('grip_pressure_kpa', -60.0).value
        self.threshold = self.declare_parameter('threshold_kpa', -40.0).value
        self.build_up = self.declare_parameter('build_up_time', 0.2).value
        self.dt = 1.0 / self.declare_parameter('frequency', 50.0).value
        self.on, self.item, self.pressure = False, '', 0.0
        self.valve = self.create_publisher(Bool, '/vacuum/valve', 10)
        self.state = self.create_publisher(VacuumState, '/vacuum/state', 10)
        self.create_subscription(String, '/vacuum/item', self.on_item, 10)
        self.create_service(SetBool, '/vacuum/set', self.on_set)
        self.create_timer(self.dt, self.step)

    def on_item(self, msg):
        self.item = msg.data

    def on_set(self, request, response):
        self.on = request.data
        self.valve.publish(Bool(data=self.on))
        response.success = True
        response.message = 'valve on' if self.on else 'valve off, release pulse'
        return response

    def step(self):
        if self.on and self.item:
            self.pressure = max(self.grip, self.pressure + self.grip * self.dt / self.build_up)
        else:
            self.pressure = 0.0             # the release valve vents at once
        # Repeated, so a valve command that was lost on the way to Gazebo is made good
        self.valve.publish(Bool(data=self.on))
        msg = VacuumState(valve_on=self.on, pressure_kpa=self.pressure, gripped=self.pressure < self.threshold)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.state.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(VacuumSim())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():          # an error while ROS is already shutting down is not one
            raise


if __name__ == '__main__':
    main()
