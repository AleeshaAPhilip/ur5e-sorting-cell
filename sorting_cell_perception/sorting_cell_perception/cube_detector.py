#!/usr/bin/env python3
"""
ROS 2 node: overhead camera image -> detected colored objects in the robot/world frame.

Subscribes:  /overhead_camera/image, /overhead_camera/camera_info
Publishes:   /detected_objects          (std_msgs/String, JSON list)
             /perception/debug_image    (annotated image, view it in rqt_image_view)
"""
import json

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from sorting_cell_perception.detection import find_objects


class CubeDetector(Node):
    def __init__(self):
        super().__init__(
            "cube_detector",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )

        # Where the camera is in the world (must match sorting_cell.sdf)
        self.declare_parameter("camera_x", -0.45)
        self.declare_parameter("camera_y", 0.0)
        self.declare_parameter("camera_z", 0.8)
        # Height of the TOP face of the cubes (pad 0.01 + cube 0.04)
        self.declare_parameter("object_top_z", 0.05)
        self.declare_parameter("ws_center_x", -0.45)
        self.declare_parameter("ws_center_y", 0.0)
        self.declare_parameter("ws_half", 0.20)

        self.bridge = CvBridge()
        self.k = None  # (fx, fy, cx, cy), filled from camera_info

        self.create_subscription(CameraInfo, "/overhead_camera/camera_info", self.info_cb, 10)
        self.create_subscription(Image, "/overhead_camera/image", self.image_cb, 10)
        self.det_pub = self.create_publisher(String, "/detected_objects", 10)
        self.dbg_pub = self.create_publisher(Image, "/perception/debug_image", 10)

        self.last_log = self.get_clock().now()
        self.get_logger().info("cube_detector started, waiting for camera_info...")

    def info_cb(self, msg: CameraInfo):
        if self.k is None:
            # K = [fx 0 cx; 0 fy cy; 0 0 1]
            self.k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
            self.get_logger().info(
                f"Got camera intrinsics: fx={self.k[0]:.1f} fy={self.k[1]:.1f} "
                f"cx={self.k[2]:.1f} cy={self.k[3]:.1f}"
            )

    def image_cb(self, msg: Image):
        if self.k is None:
            return
        fx, fy, cx, cy = self.k
        p = self.get_parameter
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        detections, annotated = find_objects(
            bgr, fx, fy, cx, cy,
            cam_x=p("camera_x").value, cam_y=p("camera_y").value, cam_z=p("camera_z").value,
            top_z=p("object_top_z").value,
            ws_center=(p("ws_center_x").value, p("ws_center_y").value),
            ws_half=p("ws_half").value,
        )

        out = String()
        out.data = json.dumps(detections)
        self.det_pub.publish(out)

        dbg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        dbg.header = msg.header
        self.dbg_pub.publish(dbg)

        # Log about once per second so the terminal stays readable
        now = self.get_clock().now()
        if (now - self.last_log).nanoseconds > 1e9:
            self.last_log = now
            summary = ", ".join(
                f"{d['color']} {d['shape']} @({d['x']:.3f},{d['y']:.3f})" for d in detections
            )
            self.get_logger().info(f"{len(detections)} object(s): {summary}")


def main():
    rclpy.init()
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
