# Rail Arm

ROS 2 packages for a 6-DOF arm on a 2.5 m linear rail that picks items with a vacuum tool and moves them between four
tote stations. It covers the robot description, simulation, motion planning, camera-guided picking, a job server and a
ros2_control hardware interface.

Built with ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, ros2_control and YOLOv8 on Ubuntu 24.04.

> **The safety logic here is for simulation and testing. It does not replace safety-rated hardware on a real machine.**

## Features

- **Camera-guided picking:** a wrist camera and a YOLOv8 detector trained on images rendered in Gazebo.
- **Closed-form inverse kinematics:** a MoveIt plugin that returns all 8 exact arm solutions and samples the rail as a 7th axis.
- **Rail interlock:** every trajectory is checked, and the rail may not move while the tool or a held item is below the tote rims.
- **Safety monitor:** area scanner fields, light curtains and an e-stop scale the robot's speed down to a stop.
- **Job server:** a queue ordered by rail travel, available as a ROS action and over HTTP.
- **Two robots in one hall:** two complete cells, each with its own planning, safety monitor and job server.
- **Desktop dashboard:** robot, rail, jobs and camera in one window, for one robot or several, written in C++.
- **Hardware interface:** homing, brakes and soft limits, with a mock bus to run it without a robot.

## Results in simulation

One robot with the vacuum tool, without windows, on a 12-core laptop with a GTX 1650. Times are simulated time.

| Check | Result |
|---|---|
| 20 picks, 5 per station, each to another station | 20 of 20, about 166 picks/hour |
| Rail positioning, each station 10 times | within 0.33 mm of the target |
| Person in the protective field | rail stands after 0.29 s and 28 mm at most |
| Light curtain broken at 0.95 m/s | rail stands after 0.76 s and 0.34 m |
| Detector on 80 rendered images it was not trained on | precision ≥ 0.99, recall ≥ 0.98 in every class |
| Tote area reached from above, up to 60 mm from the walls | 90 to 93 % (target: 95 %) |

## Status

The vacuum tool works from end to end in simulation. Two parts are open:

- **Real hardware:** `hardware:=real` refuses to start until the CAN protocol is filled in
  (`robot_arm_hardware/src/template_bus.cpp`).
- **Gripper:** `tool:=gripper` stops with a message, because its CAD does not exist yet.

## Packages

| Package | Contents |
|---|---|
| `arm_station_description` | URDF and meshes of the arm, vacuum tool and wrist camera, from CAD |
| `rail_arm_description` | the full robot: rail, carriage, arm, tool, camera and scanner |
| `robot_interfaces` | actions, messages and services |
| `robot_arm_hardware` | ros2_control hardware interface on a mock or CAN bus |
| `robot_simulation` | Gazebo world, controllers, simulated vacuum, speed scaling |
| `robot_manipulation` | MoveIt configuration, IK, rail interlock, perception, picking, hand-eye calibration |
| `robot_services` | robot state and pose checks, without moving |
| `robot_action` | single movements to a named pose or a point |
| `robot_dashboard` | desktop dashboard |
| `robot_tasks` | job server, safety monitor, HTTP API and the main launch file |

## Installation

You need Ubuntu 24.04 with ROS 2 Jazzy. This repository is the `src` folder of a colcon workspace:

```bash
mkdir -p ~/rail_arm_ws && cd ~/rail_arm_ws
git clone https://github.com/pan-k15/rail_arm.git src

source /opt/ros/jazzy/setup.bash
sudo apt install python3-fastapi python3-uvicorn can-utils
pip install --user --break-system-packages ultralytics open3d   # not in apt
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

The detector weights are not in the repository. Create them once, from the workspace folder (about 3 minutes of rendering
and 5 minutes of training on a GTX 1650):

```bash
ros2 run robot_manipulation make_dataset.py --out datasets/items --images 480
ros2 run robot_manipulation train_detector.py --data datasets/items/data.yaml --epochs 30 --out models/items.pt
```

## Usage

Run from the workspace folder, because `models/items.pt` is looked up there:

```bash
ros2 launch robot_tasks bringup.launch.py                          # Gazebo, homing, RViz and the job server
ros2 launch robot_tasks bringup.launch.py dashboard:=true api:=true
ros2 launch robot_tasks bringup.launch.py world:=two_cells dashboard:=true   # two robots, one dashboard
ros2 launch robot_tasks bringup.launch.py gui:=false rviz:=false   # without windows
ros2 launch robot_tasks bringup.launch.py hardware:=mock           # mock bus: controllers and MoveIt, no jobs
```

| Argument | Values | Default |
|---|---|---|
| `hardware` | `sim`, `mock`, `real` (not available yet) | `sim` |
| `tool` | `vacuum`, `gripper` (not available yet) | `vacuum` |
| `world` | `station`, `warehouse` (the same stations in a hall with racks), `two_cells` (a hall with two robots) | `station` |
| `gui`, `rviz` | Gazebo window, RViz | `true` |
| `tasks` | job server | `true` |
| `commands` | services and action for single movements | `true` |
| `dashboard` | dashboard window | `false` |
| `api` | HTTP job API | `false` |
| `actor` | a person who walks up to the rail and leaves | `false` |
| `weights` | detector weights | `models/items.pt` |
| `hand_eye` | result file of the hand-eye calibration | none |

To see only the robot model: `ros2 launch rail_arm_description display.launch.py`

### Pick jobs

Stations are numbered 1 to 4. The vacuum tool picks `box_small`, `pouch`, `box_medium` and `bottle_pack`.

```bash
ros2 action send_goal -f /rail_pick robot_interfaces/action/RailPick \
  "{from_station: 1, to_station: 3, item_class: pouch, count: 1}"
```

The same over HTTP, with `api:=true`:

```bash
curl -X POST localhost:8000/rail/jobs -H 'Content-Type: application/json' \
  -d '{"from_station": 1, "to_station": 3, "item_class": "pouch", "count": 1}'
curl localhost:8000/rail/jobs/<id>
curl localhost:8000/rail/status
```

The API has no login and listens on localhost only. Keep it that way unless something in front of it checks who calls.

If the job server stops with state `FAULT`, look at the robot first, then call
`ros2 service call /rail/clear_fault std_srvs/srv/Trigger`.

### Single movements

Points are in metres in the world frame, for the suction cups pointing down.

```bash
ros2 service call /robot/get_state robot_interfaces/srv/GetRobotState
ros2 service call /robot/check_pose robot_interfaces/srv/CheckPose "{tool: {x: 1.5, y: 0.45, z: 1.1}}"
ros2 action send_goal -f /robot/move robot_interfaces/action/MoveRobot "{named_pose: at_station_2}"
```

Send your own trajectories to `/rail_interlock/follow_joint_trajectory`, never directly to `/joint_trajectory_controller`:
nothing checks them there.

### Safety monitor

| Input | Speed |
|---|---|
| Person within 1.5 m of the scanner | 25 % |
| Person within 0.8 m, light curtain broken, or sensor data missing | 0 |
| E-stop: `ros2 service call /safety/estop std_srvs/srv/Trigger` | 0 until `/safety/reset` is called |

### Two robots

`world:=two_cells` starts two complete cells, `arm1` and `arm2`. Each has its own rail and stations, and its topics,
services and actions are in a ROS namespace of its own:

```bash
ros2 action send_goal -f /arm2/rail_pick robot_interfaces/action/RailPick \
  "{from_station: 1, to_station: 3, item_class: pouch, count: 1}"
```

- Coordinates and station numbers are those of the robot's own cell.
- An e-stop service call stops one robot, and the other one goes on. The dashboard's red button stops both. Each robot is
  reset on its own.
- To open the dashboard separately: `ros2 run robot_dashboard dashboard --ros-args -p robots:="[arm1, arm2]"`
- It needs a lot of memory. With about 7 GB, close other programs or use `gui:=false`.
- It runs slower than real time: at about 0.6 of it without windows. With both windows, a pick takes about 100 s.
- It works in simulation only, without RViz and the HTTP API.

## Configuration

| File | Contents |
|---|---|
| `robot_simulation/config/rail_station.yaml` | stations, totes, light curtains, scanner fields |
| `robot_simulation/config/two_cells.yaml` | names and places of the robots in `world:=two_cells` |
| `robot_simulation/config/items.yaml` | item classes; a new class needs a new dataset and training |
| `robot_manipulation/config/manipulation.yaml` | picking and placing |
| `robot_tasks/config/tasks.yaml` | job server, safety monitor, HTTP API |
| `robot_arm_hardware/config/hardware.yaml` | drives, brakes, homing; some values are placeholders |

The world origin is on the floor at the rail's left end: X along the rail, Z up, stations on +Y.

## Setting up real hardware

These steps are for later: `hardware:=real` does not start until the CAN protocol is filled in.

### Rail homing

In `sim` and `mock` the bringup homes the rail by itself. On real hardware it waits for the operator:

1. Raise the arm so that `suction_tcp` is at least 1.0 m above the floor. Homing is refused otherwise.
2. Check that the rail is clear. **The scanner does not protect anyone until the rail is homed**, and homing does not
   listen to the light curtains. Only the e-stop stops it.
3. Start it:

   ```bash
   ros2 service call /rail_homing/start robot_interfaces/srv/StartRailHoming "{operator_confirmed: true}"
   ```

The trajectory controller stays off until the rail is homed. A communication loss or an error needs a new homing.

### Rail calibration

`travel_per_pinion_turn` in `hardware.yaml` starts at the CAD value, 0.1333333 m. To calibrate it:

1. Home the rail and move it to 0.1 m. Mark the carriage position on the beam.
2. Move it to 2.4 m, always arriving from the same side. Measure the distance between the marks with a steel tape or laser.
3. New value = old value x measured distance / 2.3. Write it to `hardware.yaml`, restart, home, and measure again.

### Joint zeroing

At zero the arm stands straight up with joint 1 facing the stations. For each joint, starting at joint 1:

1. Support the arm, so nothing drops when a brake opens.
2. Bring the joint to its zero mark. Check joints 2, 3 and 5 with a level on the link, and joint 1 square to the rail.
3. Read the raw encoder value and write it as the joint's `zero_offset` in `hardware.yaml`.
4. Restart and check: the named pose `stow` has to put the cups 0.34 m from the rail axis and 1.22 m above the floor.

## Hand-eye calibration

1. Write the board to a file with `ros2 launch robot_manipulation hand_eye.launch.py print_board:=board.png`. Print it at
   true size, glue it to something flat, and enter the measured lengths in `robot_manipulation/config/hand_eye.yaml`.
2. Lay the board into a tote and start the launch file again next to the running robot.
3. Bring the arm to at least 15 views with clearly different tilt. At each one, with the arm at rest, call
   `ros2 service call /hand_eye/sample std_srvs/srv/Trigger`.
4. Call `ros2 service call /hand_eye/solve std_srvs/srv/Trigger`. It writes `hand_eye_result.yaml` and reports how far the
   board seems to move between views. More than about 3 mm means bad samples: start again.
5. Start the robot with `hand_eye:=hand_eye_result.yaml`.

## Tests

From the workspace folder:

```bash
PYTHONNOUSERSITE=1 colcon test && colcon test-result --verbose
```

`PYTHONNOUSERSITE=1` keeps a newer pytest in `~/.local` from hiding the one ROS needs. Tests that need open3d or FastAPI are
skipped if those are only installed there. Run them with:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/robot_manipulation/test src/robot_tasks/test/test_api.py
```

## Known limitations

- The detector has only seen rendered images, never a real camera image.
- The tool plate is too wide to reach items right next to the tote walls.
- The simulation grips from a 60 x 60 mm flat patch, but the four cups cover 110 x 110 mm. On the real tool, uncovered cups would leak.
- Items should weigh 2.7 kg or less, and stretched poses are best avoided: joint 3 is at its torque limit there.
- Arm accelerations, brake times and the mass of the riser extension are assumed values.

## License

Proprietary. The dashboard includes [CVUI](robot_dashboard/third_party/cvui/LICENSE.md), which is under the MIT license.
