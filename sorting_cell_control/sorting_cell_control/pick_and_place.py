#!/usr/bin/env python3
"""
Pick-and-place state machine: sort the cubes on the pad into the bin matching their color.

For each cube:
  HOME -> hover above cube -> straight down -> ATTACH -> straight up
       -> transit above its bin -> straight down -> DETACH -> straight up -> HOME

Needs running: the sim (sorting_cell_sim.launch.py) and cube_detector.

  ros2 run sorting_cell_control pick_and_place
  ros2 run sorting_cell_control pick_and_place --ros-args -p only_color:=red     (just one color)
  ros2 run sorting_cell_control pick_and_place --ros-args -p gripper:=suction    (the earlier gripper)
"""
import json
import math
import time
from collections import deque
from threading import Thread

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import Log
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from pymoveit2 import MoveIt2
from sorting_cell_control.gripper import FingerGripper, Gripper

JOINT_NAMES = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]
BASE_LINK = "base_link"
END_EFFECTOR = "tool0"
GROUP_NAME = "ur_manipulator"

HOME_JOINTS = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
HOME_XYZ = [0.492, 0.133, 0.488]
WAYPOINT = [-0.30, 0.20, 0.35]       # known-good pose, used if a direct plan from HOME fails
POS_TOL, ORI_TOL = 0.005, 0.02

# Bin centers (x, y) in base_link / world frame (must match sorting_cell.sdf)
BIN_XY = {
    "red": (-0.15, 0.45),
    "green": (-0.15, -0.45),
    "blue": (0.45, 0.00),
}

# Joint-space "above the bin" configurations (tool0 at the bin centre, z=0.30, tool pointing down).
# Computed with UR5e inverse kinematics, choosing the solution closest to HOME so the arm never
# winds its wrist up. Going there as a joint goal avoids MoveIt picking a bad random IK solution.
BIN_JOINTS = {
    "red": [1.6077, -1.5445, 2.0437, -2.07, -1.5708, 0.0369],
    "green": [-2.1774, -1.5445, 2.0437, -2.07, -1.5708, 2.535],
    "blue": [-0.3007, -1.6044, 2.1033, -2.0697, -1.5708, -1.8715],
}
DIRECT_PLAN_TIME = 1.5      # seconds for the first, direct plan before falling back to the waypoint
FULL_PLAN_TIME = 5.0

# Heights are for the tool0 flange.
HOVER_ABOVE_CUBE = 0.15     # flange above cube top, before going down
TRANSIT_Z = 0.30            # flange height while carrying (cube bottom stays above the bin walls)
# Per gripper: how far the flange is above the cube TOP when grabbing, and the flange height
# when letting go over a bin. For the fingers the pads centre on the cube (grab point is
# 0.095 m below the flange); for the suction version the cube hangs just under the flange.
GRIPPER_HEIGHTS = {
    "fingers": {"touch_above_cube": 0.075, "release_z": 0.15},
    "suction": {"touch_above_cube": 0.03, "release_z": 0.14},
}


def tool_down_quat(yaw):
    """[x, y, z, w]: tool pointing straight down, rotated by yaw about world z."""
    return [math.cos(yaw / 2.0), math.sin(yaw / 2.0), 0.0, 0.0]


GRIPPER_LINKS = ["gripper_base", "left_finger", "right_finger"]
WRIST_LINKS = ["wrist_3_link", "wrist_2_link", "wrist_1_link"]


def allow_collisions(names, rows, pairs):
    """Edit a MoveIt allowed-collision matrix. names: link names, rows: NxN list of bools,
    pairs: (a, b) link pairs that may touch. Links not in the matrix yet are appended
    (default: collision checking on). Returns (names, rows)."""
    names = list(names)
    rows = [list(r) for r in rows]
    for a, b in pairs:
        for n in (a, b):
            if n not in names:
                names.append(n)
                for r in rows:
                    r.append(False)
                rows.append([False] * len(names))
    idx = {n: i for i, n in enumerate(names)}
    for a, b in pairs:
        rows[idx[a]][idx[b]] = True
        rows[idx[b]][idx[a]] = True
    return names, rows


class PickAndPlace(Node):
    def __init__(self):
        super().__init__(
            "pick_and_place",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.declare_parameter("only_color", "")     # "" = all colors
        self.declare_parameter("max_cycles", 6)
        self.declare_parameter("gripper", "fingers")   # "fingers" or "suction"

        self.detections = []
        self.create_subscription(String, "/detected_objects", self.det_cb, 10)

        self.moveit2 = MoveIt2(
            node=self, joint_names=JOINT_NAMES, base_link_name=BASE_LINK,
            end_effector_name=END_EFFECTOR, group_name=GROUP_NAME,
            callback_group=ReentrantCallbackGroup(),
        )
        self.moveit2.max_velocity = 0.3
        self.moveit2.max_acceleration = 0.3
        self.moveit2.allowed_planning_time = 5.0
        self.moveit2.num_planning_attempts = 10

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.gripper_type = self.get_parameter("gripper").value
        if self.gripper_type not in GRIPPER_HEIGHTS:
            raise RuntimeError("parameter 'gripper' must be 'fingers' or 'suction'")
        self.touch_above = GRIPPER_HEIGHTS[self.gripper_type]["touch_above_cube"]
        self.release_z = GRIPPER_HEIGHTS[self.gripper_type]["release_z"]
        self.gripper = FingerGripper(self) if self.gripper_type == "fingers" else Gripper(self)
        self.get_logger().info(f"Using the '{self.gripper_type}' gripper")

        # Diagnostics: remember arm joint angles and MoveIt's own warnings/errors, so a failed
        # plan can print WHY it failed without needing a separate terminal.
        self.joint_pos = {}
        self.move_group_msgs = deque(maxlen=12)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(Log, "/rosout", self._on_rosout, 100)

    # ---------- helpers ----------
    def _on_joint_states(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.joint_pos[name] = pos

    def _on_rosout(self, msg):
        if msg.level >= 30 and msg.name.startswith("move_group"):   # WARN and above
            self.move_group_msgs.append(f"[{msg.name.split('.')[-1]}] {msg.msg}")

    def diagnose(self, what):
        time.sleep(0.3)   # let the last log lines arrive
        arm = [self.joint_pos.get(j) for j in JOINT_NAMES]
        if all(v is not None for v in arm):
            self.get_logger().warn(
                f"{what} failed. Arm joints now (deg): "
                + ", ".join(f"{math.degrees(v):.0f}" for v in arm)
            )
        for line in list(self.move_group_msgs)[-6:]:
            self.get_logger().warn(f"  move_group said: {line}")

    def det_cb(self, msg):
        try:
            self.detections = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def report_tool_error(self, expected, label=""):
        try:
            t = self.tf_buffer.lookup_transform(BASE_LINK, END_EFFECTOR, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"Could not read TF: {e}")
            return
        p = t.transform.translation
        self.get_logger().info(
            f"MEASURED tool0{label}: x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} | "
            f"EXPECTED: x={expected[0]:.3f} y={expected[1]:.3f} z={expected[2]:.3f} | "
            f"ERROR: dx={(p.x-expected[0])*100:+.1f} dy={(p.y-expected[1])*100:+.1f} "
            f"dz={(p.z-expected[2])*100:+.1f} cm"
        )

    def ok(self, name, success):
        # NOTE: rclpy forbids calling the SAME log line with different severities, so keep two lines
        if success:
            self.get_logger().info(f"  -> {name}: OK")
        else:
            self.get_logger().error(f"  -> {name}: FAILED")
        return success

    def go_home(self):
        """HOME, with a settle pause and a retry. If it still fails, go via the known-good
        waypoint first. Every failure prints the arm joints and MoveIt's own warnings."""
        for attempt in (1, 2):
            time.sleep(1.0)   # let the arm stop and MoveIt's state update before planning
            self.move_group_msgs.clear()
            self.moveit2.move_to_configuration(HOME_JOINTS)
            if self.ok(f"HOME (attempt {attempt})", self.moveit2.wait_until_executed()):
                return True
            self.diagnose("HOME")
        self.get_logger().warn(f"HOME failed twice, trying via the waypoint {WAYPOINT}")
        self.move_group_msgs.clear()
        if self.move_pose("waypoint", WAYPOINT, tool_down_quat(0.0)):
            time.sleep(1.0)
            self.moveit2.move_to_configuration(HOME_JOINTS)
            if self.ok("HOME (via waypoint)", self.moveit2.wait_until_executed()):
                return True
        self.diagnose("HOME via waypoint")
        return False

    def move_pose(self, name, position, quat):
        self.moveit2.move_to_pose(
            position=position, quat_xyzw=quat, cartesian=False,
            tolerance_position=POS_TOL, tolerance_orientation=ORI_TOL,
        )
        return self.ok(name, self.moveit2.wait_until_executed())

    def move_line(self, name, position, quat):
        """Straight-line (Cartesian) move; fails unless at least 95% of the line is plannable."""
        self.moveit2.move_to_pose(
            position=position, quat_xyzw=quat, cartesian=True, cartesian_fraction_threshold=0.95
        )
        return self.ok(name, self.moveit2.wait_until_executed())

    def move_pose_robust(self, name, position, quat):
        """Direct plan first; if that fails, go through the known-good waypoint."""
        self.moveit2.allowed_planning_time = DIRECT_PLAN_TIME   # fail fast, the waypoint route is reliable
        try:
            if self.move_pose(name, position, quat):
                return True
        finally:
            self.moveit2.allowed_planning_time = FULL_PLAN_TIME
        self.get_logger().warn(f"{name}: direct plan failed, trying via waypoint {WAYPOINT}")
        return self.move_pose("waypoint", WAYPOINT, quat) and self.move_pose(
            f"{name} (via waypoint)", position, quat
        )

    def current_objects(self, only_color):
        objs = [o for o in self.detections if o["color"] in BIN_XY]
        if only_color:
            objs = [o for o in objs if o["color"] == only_color]
        return objs

    def allow_gripper_collisions(self):
        """MoveIt reads the robot from the simulation, so it also sees our gripper links, but the
        stock UR collision matrix has never heard of them and may treat gripper-vs-wrist as a
        collision (which makes every plan fail). Tell it those links are allowed to touch."""
        from moveit_msgs.msg import AllowedCollisionEntry, PlanningScene, PlanningSceneComponents
        from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene

        def call(client, request, timeout=5.0):
            future = client.call_async(request)
            t0 = time.time()
            while not future.done() and time.time() - t0 < timeout:
                time.sleep(0.05)
            return future.result() if future.done() else None

        get_cli = self.create_client(GetPlanningScene, "/get_planning_scene")
        apply_cli = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        if not (get_cli.wait_for_service(timeout_sec=5.0) and apply_cli.wait_for_service(timeout_sec=5.0)):
            self.get_logger().warn("MoveIt planning scene services not available, skipping collision setup")
            return False

        get_req = GetPlanningScene.Request()
        get_req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        res = call(get_cli, get_req)
        if res is None:
            self.get_logger().warn("Could not read MoveIt's collision matrix")
            return False

        acm = res.scene.allowed_collision_matrix
        names = list(acm.entry_names)
        rows = [list(e.enabled) for e in acm.entry_values]
        pairs = [(g, w) for g in GRIPPER_LINKS for w in WRIST_LINKS]
        pairs += [(a, b) for i, a in enumerate(GRIPPER_LINKS) for b in GRIPPER_LINKS[i + 1:]]
        names, rows = allow_collisions(names, rows, pairs)

        acm.entry_names = names
        acm.entry_values = [AllowedCollisionEntry(enabled=r) for r in rows]
        scene = PlanningScene()
        scene.is_diff = True
        scene.allowed_collision_matrix = acm
        apply_req = ApplyPlanningScene.Request()
        apply_req.scene = scene
        res = call(apply_cli, apply_req)
        ok = bool(res and res.success)
        self.get_logger().info(f"Allowed gripper-vs-wrist contact in MoveIt: {'OK' if ok else 'FAILED'}")
        return ok

    # ---------- the two big steps ----------
    def pick(self, obj):
        color = obj["color"]
        x, y, top_z, yaw = obj["x"], obj["y"], obj["z"], obj["yaw"]
        quat = tool_down_quat(yaw)
        hover = [x, y, top_z + HOVER_ABOVE_CUBE]
        touch = [x, y, top_z + self.touch_above]
        self.get_logger().info(f"PICK {color} cube at x={x:.3f} y={y:.3f} (yaw {math.degrees(yaw):.0f} deg)")

        self.gripper.detach(color)   # make sure the fingers are open (no-op for suction)
        if not self.move_pose_robust("hover over cube", hover, quat):
            return False
        if not self.move_line("descend", touch, quat):
            return False
        time.sleep(0.8)
        self.report_tool_error(touch, " at grasp")
        holding = self.gripper.attach(color)
        if not holding and self.gripper_type == "fingers":
            self.get_logger().error("Grasp missed (fingers closed on nothing). Opening and giving up on this cube.")
            self.gripper.detach(color)
            self.move_line("back up", hover, quat)
            return False
        time.sleep(0.3)
        return self.move_line("lift", [x, y, TRANSIT_Z], quat)

    def place(self, color):
        bx, by = BIN_XY[color]
        quat = tool_down_quat(0.0)
        self.get_logger().info(f"PLACE {color} cube into the {color} bin at ({bx:.2f}, {by:.2f})")

        # Joint-space goal to a known-good configuration above the bin. If that fails, go HOME
        # first (HOME is next to every bin) and try once more, then fall back to a pose goal.
        moved = False
        for attempt in (1, 2):
            self.move_group_msgs.clear()
            self.moveit2.move_to_configuration(BIN_JOINTS[color])
            if self.ok(f"move above bin (joint goal, attempt {attempt})", self.moveit2.wait_until_executed()):
                moved = True
                break
            self.diagnose("move above bin")
            if attempt == 1 and not self.go_home():
                break
        if not moved and not self.move_pose("move above bin (pose goal)", [bx, by, TRANSIT_Z], quat):
            return False
        if not self.move_line("lower into bin", [bx, by, self.release_z], quat):
            return False
        time.sleep(0.5)
        self.report_tool_error([bx, by, self.release_z], " at release")
        self.gripper.detach(color)
        time.sleep(1.0)  # let the cube settle
        return self.move_line("raise", [bx, by, TRANSIT_Z], quat)

    # ---------- main loop ----------
    def run(self):
        only_color = self.get_parameter("only_color").value
        max_cycles = self.get_parameter("max_cycles").value

        if self.gripper_type == "fingers":
            try:
                self.allow_gripper_collisions()
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f"Collision matrix setup failed: {e}")
        self.gripper.release_all()   # open the fingers / undo the suction weld
        time.sleep(0.5)

        self.get_logger().info("Going HOME")
        if not self.go_home():
            return
        time.sleep(1.0)
        self.report_tool_error(HOME_XYZ, " at HOME")

        placed = {c: 0 for c in BIN_XY}
        attempts = {c: 0 for c in BIN_XY}

        for cycle in range(1, max_cycles + 1):
            time.sleep(1.0)  # let the detector see the pad with the arm out of the way
            candidates = [o for o in self.current_objects(only_color) if attempts[o["color"]] < 2]
            if not candidates:
                self.get_logger().info("No more cubes to sort.")
                break
            obj = candidates[0]
            color = obj["color"]
            attempts[color] += 1
            self.get_logger().info(f"===== Cycle {cycle}: {color} cube =====")

            if self.pick(obj) and self.place(color):
                placed[color] += 1
            else:
                self.get_logger().error(f"Cycle {cycle} failed, releasing the {color} cube and going HOME")
                self.gripper.detach(color)
            if not self.go_home():
                break

        self.get_logger().info(f"Finished. Cubes placed: {placed}")


def main():
    rclpy.init()
    node = PickAndPlace()
    executor = rclpy.executors.MultiThreadedExecutor(4)
    executor.add_node(node)
    Thread(target=executor.spin, daemon=True).start()
    time.sleep(1.0)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
