# UR5e Vision-Guided Sorting Cell (ROS 2 Jazzy + Gazebo + MoveIt 2)

A fully simulated pick-and-place cell: a **6-DOF UR5e** with a **two-finger gripper** sorts colored cubes into matching bins. An overhead camera finds the cubes with **OpenCV**, **MoveIt 2** plans collision-aware motions, and a small state machine ties it all together.

![Demo](docs/images/demo.gif)

> Full-length video (about 3 min): [docs/images/demo.mp4](docs/images/demo.mp4)

## Screenshots

| Gazebo cell | Camera detections | RViz / MoveIt |
|---|---|---|
| ![Gazebo](docs/images/cell_gazebo.png) | ![Detections](docs/images/camera_debug.png) | ![RViz](docs/images/rviz_moveit.png) |

![Finished run](docs/images/sorted.png)

## What it does

1. An overhead camera in Gazebo watches the pick pad.
2. `cube_detector` segments red / green / blue cubes (HSV), classifies the shape, and converts pixel coordinates to robot-frame coordinates using the camera intrinsics.
3. `pick_and_place` plans to a hover pose, descends in a straight line, closes the gripper, lifts, carries the cube above the bin of the same color, lowers it, and releases.
4. It repeats until the pad is empty.

## Architecture

```mermaid
flowchart LR
    CAM["Overhead camera<br/>(Gazebo)"] -->|/overhead_camera/image| DET["cube_detector<br/>(OpenCV)"]
    DET -->|/detected_objects| SM["pick_and_place<br/>(state machine)"]
    SM -->|pymoveit2| MG["MoveIt 2<br/>move_group"]
    MG --> JTC["joint_trajectory_controller"]
    SM -->|/gripper_controller/commands| GC["gripper_controller"]
    JTC --> SIM["Gazebo + gz_ros2_control<br/>UR5e + two-finger gripper"]
    GC --> SIM
    SIM --> CAM
```

## Stack

| Part | Tool |
|---|---|
| Robot | Universal Robots UR5e + custom two-finger gripper (URDF/xacro) |
| Simulation | Gazebo Harmonic, `gz_ros2_control` |
| Motion planning | MoveIt 2 (OMPL, Cartesian paths), `pymoveit2` |
| Perception | OpenCV, `cv_bridge` |
| Middleware | ROS 2 Jazzy, Ubuntu 24.04 |

## Packages

| Package | Purpose |
|---|---|
| `sorting_cell_gazebo` | World (pad, bins, camera), robot description with gripper, controllers, launch file |
| `sorting_cell_perception` | `cube_detector`: color/shape detection and pixel-to-world conversion |
| `sorting_cell_control` | `pick_and_place` state machine, gripper clients, cube spawner, test scripts |
| `sorting_cell_bringup` | Reserved for a single top-level launch file |

## Installation

Requires Ubuntu 24.04 with ROS 2 Jazzy.

```bash
sudo apt update
sudo apt install -y ros-jazzy-moveit ros-jazzy-ur ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-cv-bridge python3-opencv \
  ros-jazzy-tf2-tools ros-jazzy-rqt-image-view python3-colcon-common-extensions python3-vcstool

mkdir -p ~/sorting_cell_ws/src && cd ~/sorting_cell_ws/src
git clone https://github.com/AleeshaAPhilip/ur5e-sorting-cell.git .
vcs import < sorting_cell.repos          # pymoveit2 + UR Gazebo simulation
cd .. && rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

Each in its own terminal (run `source ~/sorting_cell_ws/install/setup.bash` first in each):

```bash
# 1. Simulation (Gazebo + RViz + MoveIt). Wait ~30 s until the arm appears.
ros2 launch sorting_cell_gazebo sorting_cell_sim.launch.py

# 2. Spawn the cubes on the pad (add --random for random positions)
ros2 run sorting_cell_control reset_cubes

# 3. Perception
ros2 run sorting_cell_perception cube_detector

# 4. Sort everything
ros2 run sorting_cell_control pick_and_place
```

Useful extras:

```bash
ros2 run rqt_image_view rqt_image_view /perception/debug_image    # what the detector sees
ros2 run sorting_cell_control pick_and_place --ros-args -p only_color:=red
ros2 launch sorting_cell_gazebo sorting_cell_sim.launch.py gripper:=suction   # simple "magic" gripper
```

## How it works

**Perception.** The camera looks straight down, so pixels map to the table plane with simple geometry:
`x = cam_x - (v - cy) * Z / fy`, `y = cam_y - (u - cx) * Z / fx`, where `Z` is the distance from the camera to the top face of the cube and `fx, fy, cx, cy` come from `camera_info`. Detected positions agree with the ground-truth cube positions to about 2 mm in simulation.

**Motion.** Free-space moves are planned with OMPL; the vertical approach, lift, lower and raise are Cartesian straight lines that must complete at least 95% of the path or the step is reported as failed. If a direct plan from HOME fails, the state machine retries through a known-good waypoint.

**Gripper.** Two prismatic fingers on `gz_ros2_control`, position-commanded through a `forward_command_controller`. After closing, the finger opening is read back from `/joint_states` to detect a missed grasp.

**Calibration check.** At grasp and release the state machine logs the measured tool position (from TF) against the commanded one.

## Results

| Metric | Value |
|---|---|
| Cubes sorted (controller count) | 30/30 over 10 runs with random cube positions |
| Fully successful runs (3/3 cubes) | 10/10 |
| Average time per cube | 31.1 s (simulation time, includes motion planning) |
| Detection accuracy vs. ground truth | ~2 mm (3 cubes, fixed layout) |

Run the benchmark yourself with `./benchmark.sh 10`. An earlier version scored 27/30 (7/10 runs): every miss was the blue bin, where MoveIt chose a twisted arm configuration. Moving to fixed joint-space targets above each bin fixed it.

"Sorted" means the controller released the cube over the correct bin. It does not check where the cube physically ended up.

## Known limitations

- The "conveyor" is a static pick pad. A moving belt is future work.
- MoveIt's planning scene does not contain the bins, pad or gripper geometry, so collision avoidance relies on conservative transit heights.
- Cubes are detected by color; yaw is estimated, but all tests so far use axis-aligned cubes.
- Grasp success depends on Gazebo contact physics (friction, finger force) and may need tuning.

## Roadmap

- Moving conveyor and pick-on-the-fly
- Add bins/table to the MoveIt planning scene
- Shape-based sorting (cube vs. cylinder) and a reject bin
- Verify cube final positions from Gazebo instead of trusting the controller count

## License

MIT, see [LICENSE](LICENSE).
