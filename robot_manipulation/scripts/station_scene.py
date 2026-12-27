#!/usr/bin/env python3
"""Puts the station into MoveIt's planning scene once, then exits."""
import sys

import rclpy
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node

from robot_manipulation.scene import station_objects
from robot_simulation import config


def main():
    rclpy.init()
    node = Node('station_scene')
    client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    if not client.wait_for_service(timeout_sec=60.0):
        node.get_logger().error('move_group does not answer; the station is NOT in the planning scene')
        return 1
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.world.collision_objects = station_objects(config.station())
    future = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
    ok = future.done() and future.result().success
    if ok:
        node.get_logger().info(f'planning scene: {len(scene.world.collision_objects)} objects')
    else:
        node.get_logger().error('the station is NOT in the planning scene')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
