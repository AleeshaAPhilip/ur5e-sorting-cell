#!/usr/bin/env python3
"""
Phase 1 checkpoint: move the UR5e from code (no RViz clicking).
Goes home -> pose A -> pose B -> pose C -> home.
"""
from threading import Thread

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.parameter import Parameter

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

# Tool pointing straight down (180 deg rotation about X), quaternion [x, y, z, w]
TOOL_DOWN = [1.0, 0.0, 0.0, 0.0]

# Positions are in base_link frame (metres). Keep them within ~0.6 m of the base.
# NOTE: in the UR URDF, base_link x points "backwards", so just try both signs
# if a pose fails to plan.
TARGET_POSES = [
    ("pose A", [-0.30, 0.20, 0.35]),
    ("pose B", [-0.30, -0.20, 0.35]),
    ("pose C", [-0.45, 0.00, 0.30]),
]


def main():
    rclpy.init()

    node = Node(
        "move_to_poses",
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
    )

    callback_group = ReentrantCallbackGroup()
    moveit2 = MoveIt2(
        node=node,
        joint_names=JOINT_NAMES,
        base_link_name=BASE_LINK,
        end_effector_name=END_EFFECTOR,
        group_name=GROUP_NAME,
        callback_group=callback_group,
    )

    # Go slow while testing
    moveit2.max_velocity = 0.3
    moveit2.max_acceleration = 0.3

    # Spin in a background thread so MoveIt2 callbacks can run
    executor = rclpy.executors.MultiThreadedExecutor(2)
    executor.add_node(node)
    Thread(target=executor.spin, daemon=True).start()
    node.create_rate(1.0).sleep()  # give connections a second to come up

    node.get_logger().info("Moving to HOME")
    moveit2.move_to_configuration(HOME_JOINTS)
    moveit2.wait_until_executed()

    for name, position in TARGET_POSES:
        node.get_logger().info(f"Moving to {name}: {position}")
        moveit2.move_to_pose(position=position, quat_xyzw=TOOL_DOWN, cartesian=False)
        moveit2.wait_until_executed()

    node.get_logger().info("Returning HOME")
    moveit2.move_to_configuration(HOME_JOINTS)
    moveit2.wait_until_executed()

    node.get_logger().info("Done!")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
