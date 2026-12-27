"""Whether the robot is free for a movement from outside the job server."""
import json

from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.msg import RailHomingState
from std_msgs.msg import Bool, Float64, String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def busy_reason(homed, status, moving):
    """Why no movement can start now; empty if one can. status: of the job server, None if it does not run."""
    if not homed:
        return 'the rail is not homed'
    if moving:
        return 'another movement is running'
    if status is None:
        return ''
    if status['fault']:
        return f'the job server has a fault: {status["fault"]}'
    if status['job'] or any(status['queues'].values()) or status['state'] != 'IDLE':
        return 'the job server is working'
    return ''


class RobotWatch:

    def __init__(self, node, group=None):
        self.node, self.homed, self.speed, self._status, self._moving = node, False, 1.0, None, False
        node.create_subscription(RailHomingState, '/rail_homing/state', self._on_homing, LATCHED, callback_group=group)
        node.create_subscription(String, '/rail/status', self._on_status, LATCHED, callback_group=group)
        node.create_subscription(Float64, '/speed_scaling', self._on_speed, 1, callback_group=group)
        node.create_subscription(Bool, '/robot/moving', self._on_moving, LATCHED, callback_group=group)

    def _on_homing(self, msg):
        self.homed = msg.homed

    def _on_status(self, msg):
        self._status = json.loads(msg.data)

    def _on_speed(self, msg):
        self.speed = msg.data

    def _on_moving(self, msg):
        self._moving = msg.data

    @property
    def moving(self):
        """A MoveRobot action is running. Not if its server is gone."""
        return self._moving and self.node.count_publishers('/robot/moving') > 0

    @property
    def status(self):
        return self._status if self.node.count_publishers('/rail/status') else None

    def busy_reason(self):
        return busy_reason(self.homed, self.status, self.moving)
