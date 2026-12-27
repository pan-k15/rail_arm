"""Services about the robot. They answer at once and never move it.

/robot/get_state (GetRobotState), /robot/check_pose (CheckPose)
"""
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from robot_interfaces.srv import CheckPose, GetRobotState

from robot_manipulation.kinematics import JOINTS
from robot_manipulation.motion import Motion, MotionError
from robot_manipulation.robot_watch import RobotWatch
from robot_simulation import config


class RobotServiceServer(Node):

    def __init__(self):
        super().__init__('robot_service_server')
        group = ReentrantCallbackGroup()
        cfg = config.station()
        self.least_height = config.rim_height(cfg) + cfg['rim_clearance'] + 0.01
        self.motion, self.watch = Motion(self), RobotWatch(self, group)
        self.create_service(GetRobotState, '/robot/get_state', self.on_state, callback_group=group)
        self.create_service(CheckPose, '/robot/check_pose', self.on_check, callback_group=group)

    def known(self):
        return self.motion.kinematics is not None and all(j in self.motion.q for j in JOINTS)

    def on_state(self, _, response):
        status = self.watch.status
        response.homed, response.speed = self.watch.homed, self.watch.speed
        response.job_state = status['state'] if status else ''
        response.named_poses = sorted(self.motion.states)
        response.busy_reason = self.watch.busy_reason() if self.known() else 'no joint states yet'
        response.ready = not response.busy_reason
        if self.known():
            q = self.motion.now()
            response.joint_names, response.joint_positions = JOINTS, q
            response.tool.x, response.tool.y, response.tool.z = map(float, self.motion.tcp(q)[:3, 3])
            response.lowest_point = float(self.motion.kinematics.lowest(q)[0])
        return response

    def on_check(self, request, response):
        if not self.known() or not self.motion.ik_client.service_is_ready():
            response.message = 'the robot or MoveIt is not running yet'
            return response
        t = request.tool
        try:
            pose = self.motion.pose_above(t.x, t.y, t.z, request.yaw, self.least_height)
        except MotionError as e:
            response.message = str(e)
            return response
        response.reachable = True
        response.joint_names, response.joint_positions = JOINTS, [float(pose[j]) for j in JOINTS]
        return response


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(3)
    executor.add_node(RobotServiceServer())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
