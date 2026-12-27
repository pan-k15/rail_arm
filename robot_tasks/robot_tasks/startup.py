"""Homes the rail and switches the trajectory controller on.

Real hardware: homing starts only when the operator calls
  ros2 service call /rail_homing/start robot_interfaces/srv/StartRailHoming "{operator_confirmed: true}"
"""
import sys
import time

import rclpy
from controller_manager_msgs.srv import SwitchController
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.msg import RailHomingState
from robot_interfaces.srv import StartRailHoming


class Startup(Node):

    def __init__(self):
        super().__init__('startup')
        self.hardware = self.declare_parameter('hardware', 'sim').value
        self.homing = None
        self.create_subscription(RailHomingState, '/rail_homing/state', self.on_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.start = self.create_client(StartRailHoming, '/rail_homing/start')
        self.switch = self.create_client(SwitchController, '/controller_manager/switch_controller')

    def on_state(self, msg):
        self.homing = msg

    def call(self, client, request, timeout=30.0):
        if not client.wait_for_service(60.0):
            raise RuntimeError(f'{client.srv_name} does not answer')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f'{client.srv_name}: no answer')
        return future.result()

    def controller(self, on):
        """The trajectory controller stays off while the hardware homes the rail."""
        request = SwitchController.Request(strictness=SwitchController.Request.STRICT)
        (request.activate_controllers if on else request.deactivate_controllers).append('joint_trajectory_controller')
        for _ in range(60):                 # the spawner may still be at work
            if self.call(self.switch, request).ok:
                return
            time.sleep(0.5)
        raise RuntimeError(f'could not switch the trajectory controller {"on" if on else "off"}')

    def run(self):
        log = self.get_logger()
        if self.hardware != 'sim':
            self.controller(False)
        log.warn('HOMING: the scanner mask is not valid yet, the rail moves slowly')
        if self.hardware == 'real':
            log.warn('HOMING waits for the operator: check that the rail is clear, then call /rail_homing/start with '
                     'operator_confirmed: true')
        else:
            for _ in range(240):            # Gazebo with its window can take a minute to come up
                answer = self.call(self.start, StartRailHoming.Request(operator_confirmed=True))
                if answer.accepted:
                    break
                time.sleep(0.5)
            else:
                raise RuntimeError(f'homing refused: {answer.message}')
        while self.homing is None or not self.homing.homed:
            rclpy.spin_once(self, timeout_sec=0.5)
            if self.homing is not None and self.homing.state == RailHomingState.FAILED:
                raise RuntimeError(f'homing failed: {self.homing.message}')
        if self.hardware != 'sim':
            self.controller(True)
        log.info('rail homed, controller on')


def main():
    rclpy.init()
    node = Startup()
    try:
        node.run()
    except RuntimeError as e:
        node.get_logger().error(str(e))
        sys.exit(1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
