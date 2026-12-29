#!/usr/bin/env python3
"""
"Suction gripper" client.

Under the hood Gazebo's DetachableJoint plugin welds a cube to the wrist link
(keeping the cube's current pose relative to the wrist) when we publish an Empty
message on /gripper/attach/cube_<color>, and releases it on /gripper/detach/cube_<color>.

Command line use (handy for testing):
  ros2 run sorting_cell_control gripper_tool open            # two-finger gripper
  ros2 run sorting_cell_control gripper_tool close
  ros2 run sorting_cell_control gripper_tool release_all     # suction gripper
  ros2 run sorting_cell_control gripper_tool attach red
  ros2 run sorting_cell_control gripper_tool detach red
"""
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, String

COLORS = ("red", "green", "blue")


class Gripper:
    def __init__(self, node, wait_fn=time.sleep):
        """wait_fn(seconds): how to wait. time.sleep when the node is spun by another thread."""
        self.node = node
        self.wait = wait_fn
        self.state = {c: "unknown" for c in COLORS}
        self.attach_pub = {
            c: node.create_publisher(Empty, f"/gripper/attach/cube_{c}", 10) for c in COLORS
        }
        self.detach_pub = {
            c: node.create_publisher(Empty, f"/gripper/detach/cube_{c}", 10) for c in COLORS
        }
        for c in COLORS:
            node.create_subscription(
                String, f"/gripper/state/cube_{c}", lambda msg, c=c: self._on_state(c, msg), 10
            )

    def _on_state(self, color, msg):
        self.state[color] = msg.data

    def attach(self, color, timeout=3.0):
        """Weld the cube to the wrist. True once Gazebo confirms ('attached')."""
        self.state[color] = "unknown"
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.attach_pub[color].publish(Empty())
            self.wait(0.3)
            if self.state[color] == "attached":
                self.node.get_logger().info(f"Gripper: {color} cube ATTACHED")
                return True
        self.node.get_logger().warn(
            f"Gripper: no 'attached' confirmation for {color} cube (is the bridge running? "
            f"is the cube already attached?)"
        )
        return False

    def detach(self, color, repeats=3):
        """Release the cube. (Gazebo stays silent if it was already detached, so we just
        send the request a few times.)"""
        for _ in range(repeats):
            self.detach_pub[color].publish(Empty())
            self.wait(0.2)
        self.node.get_logger().info(f"Gripper: {color} cube RELEASED (state: {self.state[color]})")

    def release_all(self):
        for c in COLORS:
            self.detach(c)


class FingerGripper:
    """Two-finger gripper. Same interface as Gripper (attach = close, detach = open),
    so the state machine can use either.

    Finger joint value: 0.0 = closed, 0.03 = fully open (60 mm gap). A 40 mm cube stops each
    finger at about 0.02, so a finger average between ~0.010 and ~0.028 means "holding something"."""

    OPEN, CLOSED = 0.03, 0.0
    JOINTS = ("left_finger_joint", "right_finger_joint")

    def __init__(self, node, wait_fn=time.sleep):
        self.node = node
        self.wait = wait_fn
        self.q = {j: None for j in self.JOINTS}
        self.pub = node.create_publisher(Float64MultiArray, "/gripper_controller/commands", 10)
        node.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)

    def _on_joint_states(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in self.q:
                self.q[name] = pos

    def _command(self, value, repeats=3):
        for _ in range(repeats):
            self.pub.publish(Float64MultiArray(data=[value, value]))
            self.wait(0.1)

    def width(self):
        """Average finger opening in metres per finger (None if no joint states yet)."""
        vals = [v for v in self.q.values() if v is not None]
        return sum(vals) / len(vals) if len(vals) == len(self.JOINTS) else None

    def open(self, wait_s=1.0):
        self._command(self.OPEN)
        self.wait(wait_s)

    def attach(self, color, timeout=3.0):
        """Close the fingers; True if they ended up holding something."""
        self._command(self.CLOSED)
        self.wait(1.5)
        w = self.width()
        holding = w is not None and 0.010 < w < 0.028
        self.node.get_logger().info(
            f"Gripper: closed, finger opening {w if w is None else round(w, 4)} m per finger -> "
            f"{'HOLDING the ' + color + ' cube' if holding else 'NOTHING in the gripper'}"
        )
        return holding

    def detach(self, color=None, repeats=1):
        self.open()
        self.node.get_logger().info("Gripper: opened")

    def release_all(self):
        self.open()


def main():
    rclpy.init()
    node = Node("gripper_tool")
    wait = lambda s: rclpy.spin_once(node, timeout_sec=s)  # noqa: E731
    g = Gripper(node, wait_fn=wait)
    fg = FingerGripper(node, wait_fn=wait)
    # give publishers/subscribers a moment to connect through the bridge
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)

    args = sys.argv[1:]
    if args == ["open"]:
        fg.open()
    elif args == ["close"]:
        fg.attach("cube")
    elif args == ["release_all"]:
        g.release_all()
    elif len(args) == 2 and args[0] in ("attach", "detach") and args[1] in COLORS:
        g.attach(args[1]) if args[0] == "attach" else g.detach(args[1])
    else:
        print("usage: gripper_tool open | close                      (two-finger gripper)\n"
              "       gripper_tool release_all | attach <color> | detach <color>   (suction gripper)")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
