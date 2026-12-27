"""Latest matching colour and depth image of the wrist camera, taken after a given time."""
import threading

import numpy as np
from sensor_msgs.msg import CameraInfo, Image


class Camera:

    def __init__(self, node, group=None):
        self.node, self.k, self.rgb, self.depth = node, None, {}, {}
        self.new = threading.Condition()
        node.create_subscription(Image, '/wrist_camera/image', lambda m: self._store(self.rgb, m), 2, callback_group=group)
        node.create_subscription(
            Image, '/wrist_camera/depth_image', lambda m: self._store(self.depth, m), 2, callback_group=group)
        node.create_subscription(CameraInfo, '/wrist_camera/camera_info', self._on_info, 2, callback_group=group)

    def _on_info(self, msg):
        self.k = np.array(msg.k)

    def _store(self, where, msg):
        with self.new:
            where[msg.header.stamp.sec * 10 ** 9 + msg.header.stamp.nanosec] = msg
            while len(where) > 4:
                del where[min(where)]
            self.new.notify_all()

    def take(self, timeout=10.0):
        """Colour (h, w, 3), depth in m (h, w) and K of the first pair taken after now. None if none comes in time."""
        after = self.node.get_clock().now().nanoseconds

        def pair():
            both = [t for t in self.rgb if t in self.depth and t > after]
            return min(both) if both and self.k is not None else None
        with self.new:
            if not self.new.wait_for(lambda: pair() is not None, timeout):
                return None
            t = pair()
            rgb, depth = self.rgb[t], self.depth[t]
        if rgb.encoding != 'rgb8' or depth.encoding != '32FC1':
            raise ValueError(f'camera encodings {rgb.encoding} and {depth.encoding} are not supported')
        return (np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.width, 3),
                np.frombuffer(depth.data, np.float32).reshape(depth.height, depth.width), self.k)
