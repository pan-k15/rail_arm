#!/usr/bin/env python3
"""Hand-eye calibration. Lay the board into a tote, bring the arm to 15 or more different views of it, and
  ros2 service call /hand_eye/sample std_srvs/srv/Trigger      at each view, with the arm at rest
  ros2 service call /hand_eye/solve std_srvs/srv/Trigger       at the end; writes the file given by -p out:=...
"""
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from robot_manipulation.camera import Camera
from robot_manipulation.hand_eye import Board, solve
from robot_manipulation.motion import Motion


class HandEye(Node):

    def __init__(self):
        super().__init__('hand_eye')
        share = Path(get_package_share_directory('robot_manipulation'))
        cfg = yaml.safe_load((share / 'config/hand_eye.yaml').read_text())
        self.link, self.board = cfg['link'], Board(cfg['board'])
        self.out = Path(self.declare_parameter('out', 'hand_eye_result.yaml').value)
        picture = self.declare_parameter('print_board', '').value
        if picture:
            cv2.imwrite(picture, self.board.image(200))
            self.get_logger().info(f'board written to {picture}; print it at its true size and measure it')
        group = ReentrantCallbackGroup()
        self.motion, self.camera = Motion(self), Camera(self, group)
        self.links, self.boards = [], []
        self.create_service(Trigger, '/hand_eye/sample', self.on_sample, callback_group=group)
        self.create_service(Trigger, '/hand_eye/solve', self.on_solve, callback_group=group)

    def on_sample(self, _, response):
        if self.motion.kinematics is None or len(self.motion.q) < 7:
            response.message = 'no robot description or joint states'
            return response
        q = self.motion.now()
        shot = self.camera.take(3.0)
        if shot is None:
            response.message = 'no camera image'
        elif np.abs(np.subtract(self.motion.now(), q)).max() > 1e-3:
            response.message = 'the arm is moving'
        elif (found := self.board.pose(shot[0], shot[2])) is None:
            response.message = 'the board is not seen well enough'
        elif found[1] > 1.0:
            response.message = f'the board fits badly ({found[1]:.1f} pixels off)'
        else:
            self.links.append(self.motion.kinematics.fk(self.link, q)[0])
            self.boards.append(found[0])
            response.success, response.message = True, f'{len(self.links)} samples, {found[1]:.2f} pixels off'
        return response

    def on_solve(self, _, response):
        try:
            camera, mm, deg = solve(self.links, self.boards)
        except (ValueError, cv2.error) as e:
            response.message = str(e)
            return response
        nominal = np.linalg.inv(self.motion.kinematics.fk(self.link, [0.0] * 7)[0]) @ self.motion.kinematics.fk(
            'wrist_camera_optical_frame', [0.0] * 7)[0]
        self.out.write_text(yaml.safe_dump({
            'link': self.link, 'camera_in_link': [[round(float(v), 7) for v in row] for row in camera],
            'samples': len(self.links), 'spread_mm': round(mm, 2), 'spread_deg': round(deg, 3)}))
        response.success = True
        response.message = (f'{self.out.resolve()}: the board moves by at most {mm:.1f} mm and {deg:.2f} deg between the '
                            f'views; {1000 * np.linalg.norm(camera[:3, 3] - nominal[:3, 3]):.1f} mm from the CAD position')
        return response


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(3)
    executor.add_node(HandEye())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
