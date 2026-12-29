#!/usr/bin/env python3
"""
Phase 4, step 1: vision -> arm calibration test (no gripper yet).

Waits for a detection of the chosen color, then:
  HOME -> hover above the object -> straight down to just above it -> hold -> straight up -> HOME

At the bottom it reads the tool position from TF and logs MEASURED vs EXPECTED
(error should be within ~1 cm). It then holds for a few seconds so you can
check in Gazebo that the flange is really above the cube.

Usage:
  ros2 run sorting_cell_control go_to_detection
  ros2 run sorting_cell_control go_to_detection --ros-args -p color:=green
"""
import json
import math
import time
from threading import Thread

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from pymoveit2 import MoveIt2

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
BASE_LINK = "base_link"
END_EFFECTOR = "tool0"
GROUP_NAME = "ur_manipulator"
HOME_JOINTS = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
HOME_XYZ = [0.492, 0.133, 0.488]  # where tool0 should be at HOME (from UR5e kinematics)

# A pose that is known to be reachable from HOME (it worked in move_to_poses.py).
# If planning straight from HOME to the hover pose fails, we go through this first.
WAYPOINT = [-0.30, 0.20, 0.35]

# Looser than pymoveit2's 1 mm / 0.001 rad defaults so IK has a fair chance
POS_TOL = 0.005
ORI_TOL = 0.02


def tool_down_quat(yaw):
    """Quaternion [x, y, z, w]: tool z-axis pointing straight down, rotated by `yaw` about world z.
    (= Rz(yaw) * Rx(180 deg).  yaw = 0 gives [1, 0, 0, 0], the same TOOL_DOWN as before.)"""
    return [math.cos(yaw / 2.0), math.sin(yaw / 2.0), 0.0, 0.0]


class GoToDetection(Node):
    def __init__(self):
        super().__init__(
            "go_to_detection",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.declare_parameter("color", "red")
        self.declare_parameter("hover_offset", 0.15)   # m above the object's top face
        self.declare_parameter("touch_offset", 0.03)   # m above the object's top face (flange height)
        self.declare_parameter("hold_s", 6.0)          # pause at the bottom so you can run tf2_echo

        self.detections = []
        self.create_subscription(String, "/detected_objects", self.det_cb, 10)

        self.moveit2 = MoveIt2(
            node=self,
            joint_names=JOINT_NAMES,
            base_link_name=BASE_LINK,
            end_effector_name=END_EFFECTOR,
            group_name=GROUP_NAME,
            callback_group=ReentrantCallbackGroup(),
        )
        self.moveit2.max_velocity = 0.3
        self.moveit2.max_acceleration = 0.3
        # pymoveit2 defaults to only 0.5 s of planning time and 5 attempts, which is too tight
        # for low poses near the table. Give the planner more room.
        self.moveit2.allowed_planning_time = 5.0
        self.moveit2.num_planning_attempts = 10

        # TF, so the script can measure where the tool really is
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def report_tool_error(self, expected):
        """Compare where tool0 is (from TF) with where we told it to go."""
        try:
            t = self.tf_buffer.lookup_transform(BASE_LINK, END_EFFECTOR, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"Could not read TF {BASE_LINK} -> {END_EFFECTOR}: {e}")
            return
        p = t.transform.translation
        dx, dy, dz = (p.x - expected[0]) * 100, (p.y - expected[1]) * 100, (p.z - expected[2]) * 100
        self.get_logger().info(
            f"MEASURED tool0: x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} | "
            f"EXPECTED: x={expected[0]:.3f} y={expected[1]:.3f} z={expected[2]:.3f} | "
            f"ERROR: dx={dx:+.1f} cm, dy={dy:+.1f} cm, dz={dz:+.1f} cm"
        )

    def det_cb(self, msg):
        try:
            self.detections = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def wait_for_target(self, color, timeout=15.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            for d in self.detections:
                if d["color"] == color:
                    return d
            time.sleep(0.2)
        return None

    def step(self, name, ok):
        """Log the outcome of a motion; returns True if it worked."""
        if ok:
            self.get_logger().info(f"  -> {name}: OK")
        else:
            self.get_logger().error(f"  -> {name}: FAILED")
        return ok

    def move_pose(self, label, position, quat):
        """Plan + execute a normal (joint-space) move to a pose; True if it worked."""
        self.moveit2.move_to_pose(
            position=position, quat_xyzw=quat, cartesian=False,
            tolerance_position=POS_TOL, tolerance_orientation=ORI_TOL,
        )
        return self.step(label, self.moveit2.wait_until_executed())

    def run(self):
        color = self.get_parameter("color").value
        hover_off = self.get_parameter("hover_offset").value
        touch_off = self.get_parameter("touch_offset").value
        hold_s = self.get_parameter("hold_s").value

        self.get_logger().info("Going HOME first")
        self.moveit2.move_to_configuration(HOME_JOINTS)
        if not self.step("HOME", self.moveit2.wait_until_executed()):
            return
        time.sleep(1.0)
        self.report_tool_error(HOME_XYZ)  # sanity check that TF follows the arm

        self.get_logger().info(f"Looking for a {color} object...")
        target = self.wait_for_target(color)
        if target is None:
            self.get_logger().error(f"No {color} object detected. Is cube_detector running?")
            return

        x, y, top_z, yaw = target["x"], target["y"], target["z"], target["yaw"]
        quat = tool_down_quat(yaw)
        self.get_logger().info(
            f"Target: {color} {target['shape']} at x={x:.3f} y={y:.3f} top_z={top_z:.3f} yaw={math.degrees(yaw):.1f} deg"
        )

        hover = [x, y, top_z + hover_off]
        touch = [x, y, top_z + touch_off]

        self.get_logger().info(f"Hover pose: {hover}")
        ok = self.move_pose("hover (direct from HOME)", hover, quat)
        if not ok:
            self.get_logger().warn(
                f"Direct move failed. Trying again via the known-good waypoint {WAYPOINT}"
            )
            ok = self.move_pose("waypoint", WAYPOINT, quat) and self.move_pose(
                "hover (via waypoint)", hover, quat
            )
        if not ok:
            self.get_logger().error("Could not reach the hover pose, stopping here (not going down).")
            return
        time.sleep(1.0)
        self.report_tool_error(hover)

        self.get_logger().info(f"Straight down to: {touch}")
        self.moveit2.move_to_pose(
            position=touch, quat_xyzw=quat, cartesian=True,
            cartesian_fraction_threshold=0.95,  # fail loudly if the straight line is blocked
        )
        if not self.step("descend", self.moveit2.wait_until_executed()):
            self.get_logger().error("Straight-down move failed, stopping here.")
            return

        time.sleep(1.0)  # let the arm settle
        self.report_tool_error(touch)
        self.get_logger().info(
            f"Holding {hold_s:.0f} s so you can look at Gazebo: is the flange right above the {color} cube?"
        )
        time.sleep(max(hold_s - 1.0, 0.0))

        self.get_logger().info("Straight back up")
        self.moveit2.move_to_pose(
            position=hover, quat_xyzw=quat, cartesian=True, cartesian_fraction_threshold=0.95
        )
        self.step("ascend", self.moveit2.wait_until_executed())

        self.get_logger().info("Returning HOME")
        self.moveit2.move_to_configuration(HOME_JOINTS)
        self.step("HOME", self.moveit2.wait_until_executed())
        self.get_logger().info("Done!")


def main():
    rclpy.init()
    node = GoToDetection()
    executor = rclpy.executors.MultiThreadedExecutor(3)
    executor.add_node(node)
    Thread(target=executor.spin, daemon=True).start()
    time.sleep(1.0)  # let subscriptions / action clients connect
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
