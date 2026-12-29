#!/usr/bin/env python3
"""
(Re)spawn the three colored cubes on the pick pad, then release them from the gripper.

Why a script and not part of the world file? Gazebo's DetachableJoint plugin welds a cube to
the wrist the first time it sees it. If the cubes already exist while the arm is still
"jumping" to its start pose, they get dragged along. Spawning them afterwards (arm at rest)
and releasing right away avoids that.

Usage (sim must be running):
  ros2 run sorting_cell_control reset_cubes             # fixed, known positions
  ros2 run sorting_cell_control reset_cubes --random    # random positions on the pad
"""
import random
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node

from sorting_cell_control.gripper import Gripper

WORLD = "sorting_cell"
COLORS = ("red", "green", "blue")
RGBA = {"red": "0.9 0.1 0.1 1", "green": "0.1 0.8 0.1 1", "blue": "0.1 0.2 0.9 1"}
FIXED_XY = {"red": (-0.45, 0.00), "green": (-0.38, 0.07), "blue": (-0.52, -0.07)}
PAD_CENTER = (-0.45, 0.0)
SIDE = 0.04
MASS = 0.05
CUBE_Z = 0.01 + SIDE / 2  # on top of the 1 cm pick pad


def cube_sdf(name, x, y, rgba):
    i = MASS * SIDE * SIDE / 6.0
    return (
        f"<sdf version='1.9'><model name='{name}'><pose>{x} {y} {CUBE_Z} 0 0 0</pose>"
        f"<link name='link'><inertial><mass>{MASS}</mass><inertia>"
        f"<ixx>{i:.6e}</ixx><iyy>{i:.6e}</iyy><izz>{i:.6e}</izz>"
        f"<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>"
        f"<collision name='col'><geometry><box><size>{SIDE} {SIDE} {SIDE}</size></box></geometry>"
        f"<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>"
        f"<visual name='vis'><geometry><box><size>{SIDE} {SIDE} {SIDE}</size></box></geometry>"
        f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>"
        f"</link></model></sdf>"
    )


def gz_service(service, reqtype, req, timeout_ms=4000):
    r = subprocess.run(
        ["gz", "service", "-s", service, "--reqtype", reqtype, "--reptype", "gz.msgs.Boolean",
         "--timeout", str(timeout_ms), "--req", req],
        capture_output=True, text=True,
    )
    return r.returncode == 0 and "true" in r.stdout.lower(), (r.stdout + r.stderr).strip()


def random_positions(min_dist=0.09, half=0.10):
    pts = []
    while len(pts) < len(COLORS):
        x = PAD_CENTER[0] + random.uniform(-half, half)
        y = PAD_CENTER[1] + random.uniform(-half, half)
        if all((x - px) ** 2 + (y - py) ** 2 >= min_dist ** 2 for px, py in pts):
            pts.append((x, y))
    return pts


def main():
    use_random = "--random" in sys.argv[1:]
    positions = dict(zip(COLORS, random_positions())) if use_random else FIXED_XY

    for c in COLORS:  # remove old cubes (fine if they do not exist yet)
        gz_service(f"/world/{WORLD}/remove", "gz.msgs.Entity", f'name: "cube_{c}" type: MODEL')
    time.sleep(0.5)

    for c in COLORS:
        x, y = positions[c]
        ok, out = gz_service(
            f"/world/{WORLD}/create", "gz.msgs.EntityFactory", f'sdf: "{cube_sdf(f"cube_{c}", x, y, RGBA[c])}"'
        )
        print(f"spawn cube_{c} at ({x:.3f}, {y:.3f}): {'OK' if ok else 'FAILED  ' + out}")
        if not ok:
            print("Is the sim running and not closed? Is the world called 'sorting_cell'?")
            return

    time.sleep(1.5)  # the plugin welds each new cube to the wrist right now ...
    rclpy.init()
    node = Node("reset_cubes")
    g = Gripper(node, wait_fn=lambda s: rclpy.spin_once(node, timeout_sec=s))
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    g.release_all()  # ... so let them go again, right where they are
    node.destroy_node()
    rclpy.shutdown()
    print("Done. Cubes are on the pad and free.")


if __name__ == "__main__":
    main()
