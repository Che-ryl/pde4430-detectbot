# pde4430-detectbot
PDE4430 Mobile Robotics – DetectBot, ROS 2 Jazzy 

# pde4430-detectbot

PDE4430 Mobile Robotics coursework: **DetectBot**, a differential-drive robot with two hinged
claws that delivers a large sphere, a small sphere and a cylinder into the loading bay of the
`assessment_bay` Gazebo world. ROS 2 Jazzy, Gazebo Harmonic.

Video presentation: **[TODO: add link]**

## Contents

1. [Status](#status)
2. [Setup](#setup)
3. [Running the project](#running-the-project)
4. [Robot design and approach](#robot-design-and-approach)
5. [Architecture](#architecture)
6. [Packages and why they were used](#packages-and-why-they-were-used)
7. [Testing](#testing)
8. [SLAM and the lidar](#slam-and-the-lidar)
9. [Compliance with the brief](#compliance-with-the-brief)
10. [Repository layout and git workflow](#repository-layout-and-git-workflow)
11. [Troubleshooting](#troubleshooting)
12. [Limitations and future work](#limitations-and-future-work)

## Status

| Area | State |
|---|---|
| Robot model (Xacro, macros, inertia and collision on every link) | Done |
| Gazebo simulation with `ros2_control` (wheels and claws) | Done |
| Keyboard teleoperation | Done |
| Folds into the 0.5 m x 0.5 m footprint at spawn | Done (by design, **[TODO: confirm by measuring in Gazebo]**) |
| Small sphere pushed into the bay by teleoperation | Done |
| Cylinder | **[TODO: test and record result]** |
| Large sphere | **[TODO: test and record result]** |
| Camera in RViz | Done |
| SLAM (`slam_toolbox`) | Launch files written and the node starts, but no map could be built (lidar does not work in the development VM, see [SLAM and the lidar](#slam-and-the-lidar)) |
| Nav2, waypoints, autonomous pushing | Not attempted |
| Camera object detection | **[TODO: state whether the detector branch is merged; delete this row if not]** |

## Setup

Tested on Ubuntu 24.04 in a VMware virtual machine.

```bash
# 1. Dependencies
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server

# 2. Workspace: this repository plus the teacher's arena
mkdir -p ~/detectbot_/src
cd ~/detectbot_/src
git clone https://github.com/Che-ryl/pde4430-detectbot.git
git clone https://github.com/sameerkishore/ros2_assessment_world.git

# 3. Build (always from the workspace root, never from src)
cd ~/detectbot_
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Every new terminal needs `source /opt/ros/jazzy/setup.bash` and
`source ~/detectbot_/install/setup.bash`. Adding both lines to `~/.bashrc` does this automatically.

The arena (`assessment_bay`) is the teacher's package. It is cloned next to this repository and is
not modified or committed here.

## Running the project

Open three terminals and source the workspace in each.

```bash
# Terminal 1: Gazebo, robot, controllers, sensor bridge and RViz
ros2 launch detectbot_description sim.launch.py

# Terminal 2: drive. The Jazzy controller needs TwistStamped, hence stamped:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true

# Terminal 3: claws (see the table below)
ros2 topic pub --once /claw_controller/commands std_msgs/msg/Float64MultiArray "{data: [2.5, 2.5]}"
```

Launch arguments for `sim.launch.py`:

| Argument | Default | Meaning |
|---|---|---|
| `render_engine` | `ogre` | Gazebo render engine (`ogre` works in a VM, `ogre2` on native machines) |
| `spawn_objects` | `true` | `false` gives an empty arena |
| `layout` | `fixed` | `random` places the objects at random positions |
| `seed` | `-1` | Seed for the random layout |
| `rviz` | `true` | Open RViz |

Example: `ros2 launch detectbot_description sim.launch.py layout:=random seed:=7`

### Teleoperation

`i` forward, `,` back, `j` and `l` turn, `k` stop. Press `z` several times to lower the speed
before pushing. The robot is easier to control at about 0.15 m/s, and a fast hit makes the spheres
bounce away.

### Claw commands

One number drives both claws, because their joint axes are mirrored.

| Command `data` | Claw pose | Used for |
|---|---|---|
| `[0.0, 0.0]` | Folded along the sides | Spawn pose |
| `[2.5, 2.5]` | Open wide (about 37 degrees outward) | Approaching a large object |
| `[3.14, 3.14]` | Parallel, pointing forward | Pushing the cylinder |
| `[3.6, 3.6]` | Closed (about 26 degrees inward) | Trapping the small sphere |

Check that everything started with `ros2 control list_controllers`. It should show
`joint_state_broadcaster`, `diff_drive_controller` and `claw_controller` as `active`.

### Delivery procedure used

**[TODO: describe, in your own words, how you pushed the small sphere in: claw angles, approach
direction, speed, how you entered the bay and how you released it. Repeat for the other two
objects once tested.]**

## Robot design and approach

### Design

| Part | Description |
|---|---|
| Chassis | 0.30 x 0.30 x 0.08 m box, 10 kg, so it can push the 1 kg sphere without slipping |
| Drive | Two wheels (radius 0.06 m, 0.36 m apart, friction 1.0) and two frictionless casters, front and rear |
| Claws | Two 0.35 m plates, 0.16 m tall (0.03 to 0.19 m above the floor), hinged at the front corners, friction 0.1 |
| Camera | 640 x 480 RGB, 10 Hz, tilted 0.3 rad down, mounted on a post at the front |
| Lidar | 360 degree lidar on a post, **disabled by default** (see [SLAM and the lidar](#slam-and-the-lidar)) |
| Mass | About 11.5 kg in total |

The model is split across three Xacro files so each does one job:
`detectbot.urdf.xacro` (geometry and joints, using macros for wheels, casters and claws),
`inertial_macros.xacro` (inertia for boxes, cylinders and spheres) and
`detectbot.gazebo.xacro` (`ros2_control` joints, the Gazebo plugin and the sensors).

### How the claws fold

At joint angle 0 each claw lies folded back along the side of the robot, outside the wheel. The
folded pose is built into the model, so the robot is already inside the footprint at the moment it
spawns: about 0.48 m wide and 0.36 m long by design. Two things make one command drive both claws:
the joint origins are rotated by 180 degrees and the two axes are mirrored.

### Why this design suits the objects

* **Large sphere (0.6 m, 1 kg):** with the claws open, the flat chassis front and the two plates
  form a pocket. The sphere can only move a few centimetres sideways before a plate stops it, so a
  slow push keeps it centred on the way to the 1.0 m opening.
* **Small sphere (0.2 m, 0.3 kg):** it is driven in with the claws open, then the claws are closed.
  The plate tips end up closer together than the sphere's diameter, so it cannot roll out.
* **Cylinder (0.4 m tall, 0.5 kg):** the plates stop at 0.19 m, just below the cylinder's centre of
  mass, so it is pushed instead of tipped. Low friction on the plates lets it slide along them.
* **Weight and speed limits:** the chassis is heavy enough not to be pushed back, and the
  controller limits speed to 0.6 m/s with acceleration limits, so the robot can be lined up with
  the opening.

### Earlier design and what changed

The first version had a fixed V-shaped pusher (two plates at 40 degrees, later 55 degrees). It could
push the cylinder but not the small sphere, which rolled out of the front of the V, and the large
sphere bounced off at normal teleop speed. The hinged claws replaced it so the robot can open to
approach an object and close to hold it. A fixed hook at each claw tip, as first sketched, would
point outward when the claw folds back, so the claws close by swinging inward instead.
The V-pusher version remains in the git history on `main`.

## Architecture

![rqt_graph](docs/rqt_graph.png)

The graph above was captured with the simulation, teleop and `slam_toolbox` running. The
`/transform_listener_impl_*` nodes are RViz. `/launch_ros_*` is the launch system managing
`slam_toolbox`'s lifecycle. `/object_spawn_bridge` belongs to the arena package, which uses it to
spawn the objects. The robot does not use it.

```mermaid
flowchart LR
  teleop[teleop_twist_keyboard] -->|"/cmd_vel (TwistStamped)"| ddc[diff_drive_controller]
  ddc --> cm[controller_manager in Gazebo]
  claw_in[ros2 topic pub] -->|"/claw_controller/commands"| cc[claw_controller]
  cc --> cm
  cm --> gz[Gazebo robot model]
  gz --> jsb[joint_state_broadcaster]
  jsb -->|"/joint_states"| rsp[robot_state_publisher]
  rsp -->|"/tf"| rviz[RViz]
  ddc -->|"/odom and odom to base_link TF"| rviz
  gz -->|"camera, clock via ros_gz_bridge"| rviz
```

### Nodes

| Node | Role |
|---|---|
| `gz_ros_control` / `controller_manager` | Created by the `gz_ros2_control` plugin inside Gazebo. It hosts the controllers and talks to the simulated joints. |
| `joint_state_broadcaster` | Publishes `/joint_states` for the wheels and claws |
| `diff_drive_controller` | Converts `/cmd_vel` into wheel speeds and publishes `/odom` and the `odom` to `base_link` transform |
| `claw_controller` | Position controller for the two claw joints |
| `robot_state_publisher` | Publishes the transforms of every link from the robot description and joint states |
| `ros_gz_bridge` | Carries `/clock` and the camera topics from Gazebo into ROS |
| `teleop_twist_keyboard` | Keyboard driving |
| `rviz2` | Visualisation (robot model, TF, camera) |
| `slam_toolbox` | Started separately with `slam.launch.py` (see below) |

### Topics

| Topic | Type | Publisher |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | teleop, read by `diff_drive_controller` |
| `/claw_controller/commands` | `std_msgs/Float64MultiArray` | user, read by `claw_controller` |
| `/odom` | `nav_msgs/Odometry` | `diff_drive_controller` |
| `/joint_states` | `sensor_msgs/JointState` | `joint_state_broadcaster` |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | controller, `robot_state_publisher` |
| `/robot_description` | `std_msgs/String` | `robot_state_publisher` |
| `/camera/image_raw`, `/camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | Gazebo camera via `ros_gz_bridge` |
| `/clock` | `rosgraph_msgs/Clock` | Gazebo via `ros_gz_bridge` |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo lidar (only with the lidar enabled) |
| `/map` | `nav_msgs/OccupancyGrid` | `slam_toolbox` (no valid data, see below) |

### Frames

`odom -> base_link ->` wheels, casters, claws, `camera_mount -> camera_link`,
`lidar_mount`, `lidar_body -> lidar_link`. The root link is `base_link`. A `view_frames` export is in
`docs/`. **[TODO: add the frames PDF to docs/ and link it here]**

## Packages and why they were used

| Package | What it does here | Why it fits |
|---|---|---|
| `ros-jazzy-xacro` | Processes the three Xacro files into one URDF | Macros remove repeated wheel, caster and claw definitions |
| `ros-jazzy-ros-gz` (`ros_gz_sim`, `ros_gz_bridge`) | Spawns the robot and bridges the clock and camera topics | The standard link between ROS 2 and Gazebo Harmonic |
| `ros-jazzy-gz-ros2-control` | Runs the controller manager inside Gazebo | Gives the same interface a real robot would use. Only the hardware plugin would change. |
| `ros-jazzy-ros2-controllers` | `diff_drive_controller`, `joint_state_broadcaster`, `position_controllers` | Ready-made, tested controllers instead of custom wheel code |
| `ros-jazzy-teleop-twist-keyboard` | Keyboard driving | Simple and enough for manual delivery |
| `ros-jazzy-slam-toolbox`, `ros-jazzy-nav2-map-server` | Mapping and map saving | Standard 2D lidar SLAM, but unusable here (see below) |
| `ros-jazzy-joint-state-publisher-gui` | Only for the model-only RViz view | |
| `assessment_bay` (teacher's repository) | The arena and the object spawner | Provided for the assessment |

## Testing

| Test | Result |
|---|---|
| Robot spawns on the start pad inside the 0.5 m x 0.5 m footprint | **[TODO: confirm]** |
| `ros2 control list_controllers` shows three active controllers | **[TODO: confirm]** |
| Wheels respond to `/cmd_vel` | Pass (driven by teleop) |
| Claws fold, open, parallel and close on command | **[TODO: confirm each pose]** |
| Small sphere pushed into the bay (fixed layout) | Pass |
| Small sphere, random layouts | **[TODO]** |
| Cylinder pushed into the bay | **[TODO]** |
| Large sphere pushed through the opening into the bay | **[TODO]** |
| Number of corrections per object | **[TODO: record for the video]** |

## SLAM and the lidar

`slam.launch.py` and `config/slam_params.yaml` start `slam_toolbox` in online asynchronous mode.
The node starts, becomes `active` and finds the right frames (`odom` and `base_link`). It could not
build a map, because the simulated lidar produced no usable data in the development VM:

| Render engine | What `/scan` contained |
|---|---|
| `ogre` | Every ray at exactly the minimum range, so the lidar never saw the arena |
| `ogre2` | Every ray `inf`, and Gazebo flickered |

The transforms and timestamps checked out, so this points to the VM's graphics, not the robot
description. The camera renders correctly in the same VM. **[TODO: confirm VMware 3D acceleration
was enabled for these tests and add the output of `glxinfo -B | grep -E "renderer|version"`.]**

The lidar is therefore switched off by default. To try it on a machine with working GPU rendering,
set `use_lidar` to `true` in `urdf/detectbot.urdf.xacro`, relaunch, and check
`ros2 topic echo /scan --once --field ranges`. Then run `ros2 launch detectbot_description
slam.launch.py` and save the map with
`ros2 run nav2_map_server map_saver_cli -f maps/arena`. Run the simulation with
`spawn_objects:=false` for the map, so the objects are not part of it.

Without a map Nav2 and waypoint navigation were not attempted.

## Compliance with the brief

* Objects move only through physical contact with the claws. No plugin, service or joint teleports,
  attaches or sets the pose of any object.
* No Gazebo ground-truth topics are used by the robot. The only inputs are its own camera,
  joint states and odometry.
* The robot fits inside 0.5 m x 0.5 m at spawn because the claws are folded in the model itself.
* Autonomy: **[TODO: describe what you reached, for example the colour detector, or state that
  operation is manual.]**

## Repository layout and git workflow

```text
pde4430-detectbot/
|-- README.md
|-- docs/                       rqt_graph and frames exports
`-- detectbot_description/      the single ROS 2 package (ament_python)
    |-- urdf/                   detectbot.urdf.xacro, detectbot.gazebo.xacro, inertial_macros.xacro
    |-- launch/                 sim.launch.py, slam.launch.py, display.launch.py
    |-- config/                 detectbot_controllers.yaml, slam_params.yaml
    |-- rviz/                   detectbot.rviz
    |-- maps/                   (empty: no map could be built)
    |-- resource/, setup.py, setup.cfg, package.xml
    `-- detectbot_description/  Python package folder
```

`display.launch.py` shows the model in RViz without Gazebo. **[TODO: confirm it still works after
the Xacro split, or remove it.]**

Work was done on feature branches and merged into `main`: **[TODO: list the branch names, for
example `feature/hinged-jaws`]**. Commits are small and split by topic (package scaffolding,
Xacro, controllers, launch files, SLAM, claws).

## Troubleshooting

| Problem | Fix |
|---|---|
| Build fails on a file that no longer exists | Stale build cache: `rm -rf build/detectbot_description install/detectbot_description`, then rebuild |
| New launch, config or Xacro files are not found | Rebuild from `~/detectbot_`. With `--symlink-install` only existing files are linked, and new folders must be listed in `setup.py` `data_files`. |
| Controllers never start | The `config` folder was not installed, or an old Gazebo is still running: `pkill -f "gz sim"` |
| `Failed to compute odom pose` from SLAM | The SLAM yaml was not installed, so `base_frame` stayed `base_footprint`. Check `ros2 param get /slam_toolbox base_frame` says `base_link`, and that only one `slam_toolbox` is running. |
| Teleop does nothing | The controller needs `TwistStamped`: use `-p stamped:=true` |
| Pasted terminal commands fail with strange characters | Turn off bracketed paste (`bind 'set enable-bracketed-paste off'`) or type the command |
| Harmless warnings | KDL warning about the root link inertia, `gz_frame_id not defined in SDF`, and `Velocity command timed out` when idle |

## Limitations and future work

* The large sphere and the cylinder still need testing. **[TODO: update with results.]**
* Pushing is manual. A hand-driven approach needs a slow, steady speed, because a fast hit makes
  the spheres bounce.
* Lidar, SLAM and Nav2 could not be used in the VM. With working GPU rendering the next steps are
  mapping the empty arena, then loading the map in Nav2.
* The wheel frames showed `No transform` in RViz in some runs. **[TODO: state whether this still
  happens.]** `/joint_states` is published, so it does not affect driving.
* Possible improvements: a camera node that finds the yellow bay strip and the coloured objects, a
  keyboard node for the claws, and a controller that lines the robot up with the opening.
