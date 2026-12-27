"""The bringup command on the mock bus: home, all named states, rail rule, soft limit, brakes. Takes about 40 s."""
import os
import re
import signal
import subprocess
import tempfile
import threading
import time

import numpy as np
import pytest
import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from geometry_msgs.msg import Point
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.action import MoveRobot
from robot_interfaces.msg import RailHomingState
from robot_interfaces.srv import CheckPose, GetRobotState, StartRailHoming
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robot_manipulation.motion import Motion, MotionError

DOMAIN = 60 + os.getpid() % 40


@pytest.fixture(scope='module')
def robot():
    log = tempfile.NamedTemporaryFile('w+', suffix='.log')
    launch = subprocess.Popen(
        ['ros2', 'launch', 'robot_tasks', 'bringup.launch.py', 'hardware:=mock', 'rviz:=false'], stdout=log,
        stderr=subprocess.STDOUT, start_new_session=True, env={**os.environ, 'ROS_DOMAIN_ID': str(DOMAIN)})
    rclpy.init(domain_id=DOMAIN)
    node = rclpy.create_node('test_mock_bringup')
    node.homing = []
    node.create_subscription(RailHomingState, '/rail_homing/state', node.homing.append,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    executor = MultiThreadedExecutor(3)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    node.motion = Motion(node)
    node.log = lambda: open(log.name).read()
    yield node
    executor.shutdown()
    rclpy.shutdown()
    for s, wait in ((signal.SIGINT, 10), (signal.SIGKILL, 5)):
        try:
            os.killpg(launch.pid, s)
            launch.wait(wait)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            continue


def until(condition, timeout):
    end = time.time() + timeout
    while not condition() and time.time() < end:
        time.sleep(0.05)
    return condition()


def rail_goal(motion, position, seconds):
    motion.execute(JointTrajectory(joint_names=['rail_joint'], points=[
        JointTrajectoryPoint(positions=[(motion.q['rail_joint'] + position) / 2], time_from_start=Duration(sec=seconds)),
        JointTrajectoryPoint(positions=[position], time_from_start=Duration(sec=2 * seconds))]))


def test_homes_by_itself(robot):
    assert until(lambda: robot.homing and robot.homing[-1].state in (RailHomingState.HOMED, RailHomingState.FAILED), 60)
    assert robot.homing[-1].homed, robot.homing[-1].message
    robot.motion.wait_ready(30)
    assert robot.motion.q['rail_joint'] == pytest.approx(0.010, abs=1e-4)


def test_all_named_states(robot):
    motion = robot.motion
    names = ['home', 'at_station_1', 'at_station_2', 'at_station_3', 'at_station_4', 'stow', 'scan']
    assert set(names) == set(motion.states)
    for name in names:
        motion.go(name)
        assert until(lambda: all(abs(motion.q[j] - v) < 2e-3 for j, v in motion.states[name].items()), 2), name


def test_rail_stays_with_the_tool_low(robot):
    motion = robot.motion
    motion.go({'joint2': 0.9})
    assert motion.kinematics.lowest(motion.now())[0] < motion.rim
    rail = motion.q['rail_joint']
    with pytest.raises(MotionError, match='interlock'):
        rail_goal(motion, rail - 0.2, 1)
    time.sleep(0.5)
    assert motion.q['rail_joint'] == pytest.approx(rail, abs=1e-5)
    client = robot.create_client(StartRailHoming, '/rail_homing/start')
    answer = motion.call(client, StartRailHoming.Request(operator_confirmed=True))
    assert not answer.accepted
    motion.go('stow')


def test_soft_limit(robot):
    try:
        rail_goal(robot.motion, 2.6, 2)
    except MotionError:
        pass
    assert robot.motion.q['rail_joint'] <= 2.495 + 1e-6


def move(robot, **goal):
    client = ActionClient(robot, MoveRobot, '/robot/move')
    assert client.wait_for_server(20)
    seen = []
    handle = robot.motion.wait(client.send_goal_async(MoveRobot.Goal(**goal), lambda m: seen.append(m.feedback)), 10)
    return handle, seen


def state(robot):
    return robot.motion.call(robot.create_client(GetRobotState, '/robot/get_state'), GetRobotState.Request())


def test_state_and_pose_services(robot):
    assert robot.create_client(GetRobotState, '/robot/get_state').wait_for_service(20)
    s = state(robot)
    assert s.ready and s.homed and s.busy_reason == ''
    assert list(s.joint_names)[0] == 'rail_joint' and len(s.joint_positions) == 7 and 'stow' in s.named_poses
    client = robot.create_client(CheckPose, '/robot/check_pose')

    def ask(x, y, z):
        return robot.motion.call(client, CheckPose.Request(tool=Point(x=x, y=y, z=z)))
    good = ask(1.5, 0.45, 1.1)
    assert good.reachable and robot.motion.tcp(list(good.joint_positions))[:3, 3] == pytest.approx([1.5, 0.45, 1.1], abs=1e-4)
    assert 'pick job' in ask(1.5, 0.45, 0.8).message
    assert 'out of reach' in ask(1.5, 3.0, 1.1).message


def test_move_action(robot):
    handle, _ = move(robot, named_pose='nowhere')
    assert not handle.accepted
    handle, seen = move(robot, named_pose='at_station_1')
    assert handle.accepted
    assert until(lambda: not state(robot).ready, 2) and not move(robot, named_pose='stow')[0].accepted
    assert robot.motion.wait(handle.get_result_async(), 20).result.success
    assert seen and seen[-1].progress > 0.5
    handle, _ = move(robot, tool=Point(x=1.5, y=0.45, z=1.1))
    assert robot.motion.wait(handle.get_result_async(), 20).result.success
    assert until(lambda: abs(robot.motion.tcp()[0, 3] - 1.5) < 2e-3, 1)
    assert robot.motion.tcp()[:3, 3] == pytest.approx([1.5, 0.45, 1.1], abs=2e-3)
    handle, _ = move(robot, tool=Point(x=1.5, y=0.45, z=0.8))
    result = robot.motion.wait(handle.get_result_async(), 20).result
    assert not result.success and 'pick job' in result.message


def test_cancelled_move_brakes(robot):
    """A cancelled motion slows down with the set deceleration; it neither stops dead nor carries on."""
    track = []

    def on_state(m):
        track.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.position[m.name.index('rail_joint')]))
    robot.motion.go('home')
    listener = robot.create_subscription(JointState, '/joint_states', on_state, 50)
    handle, _ = move(robot, named_pose='at_station_4')
    assert until(lambda: robot.motion.q['rail_joint'] > 0.6, 10)
    robot.motion.wait(handle.cancel_goal_async(), 5)
    assert 'cancelled' in robot.motion.wait(handle.get_result_async(), 5).result.message
    time.sleep(1.5)
    robot.destroy_subscription(listener)
    t, x = np.array(track).T
    # Speed over 0.1 s, then how long it takes from 90 % to 10 % of the top speed
    grid = np.arange(t[0], t[-1], 0.02)
    v = np.gradient(np.interp(grid, t, x), grid)
    v = np.convolve(v, np.ones(5) / 5, 'same')
    top = int(v.argmax())
    fast = top + int(np.flatnonzero(v[top:] > 0.9 * v[top])[-1])
    slow = top + int(np.flatnonzero(v[top:] < 0.1 * v[top])[0])
    braking = 0.8 * v[top] / (grid[slow] - grid[fast])
    print(f'top speed {v[top]:.2f} m/s, braking {braking:.2f} m/s2, stopped at {x[-1]:.3f} m')
    assert v[top] > 0.3 and x[-1] < 1.5
    assert braking < 2.5                                 # set to 1.5; stopping dead would be far more
    assert np.ptp(x[t > t[-1] - 0.4]) < 1e-4             # stands still
    assert until(lambda: state(robot).ready, 2)


def test_brakes_engage_before_the_servo_lets_go(robot):
    switch = robot.create_client(SwitchController, '/controller_manager/switch_controller')
    assert robot.motion.call(switch, SwitchController.Request(
        deactivate_controllers=['joint_trajectory_controller'], strictness=2)).ok
    component = robot.create_client(SetHardwareComponentState, '/controller_manager/set_hardware_component_state')
    request = SetHardwareComponentState.Request(name='rail_arm')
    request.target_state.label = 'inactive'
    assert robot.motion.call(component, request).ok
    # The release may only start while the servo holds, and the component is inactive only after both brakes are on
    events = re.findall(r'(joint[23]: holding, brake release started|joint[23]: brake on|deactivated: brakes on)', robot.log())
    print(events)
    assert sorted(events[:2]) == [f'joint{j}: holding, brake release started' for j in (2, 3)]
    assert sorted(events[-3:-1]) == [f'joint{j}: brake on' for j in (2, 3)]
    assert events[-1] == 'deactivated: brakes on'
    assert len(events) == 5
