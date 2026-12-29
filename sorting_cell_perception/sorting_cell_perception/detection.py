"""
Pure OpenCV detection logic (no ROS in here, so it is easy to test).

Camera geometry for our world:
  - camera at (cam_x, cam_y, cam_z), looking straight down
  - image UP    = world +x
  - image LEFT  = world +y
So:  x_w = cam_x - (v - cy) * Z / fy
     y_w = cam_y - (u - cx) * Z / fx
where Z = cam_z - top_z is the distance from the camera to the TOP face of the object.
"""
import math

import cv2
import numpy as np

# OpenCV HSV: H is 0..179. Low V minimums so cubes sitting in the arm's shadow still count.
COLOR_RANGES = {
    "red": [((0, 100, 40), (10, 255, 255)), ((170, 100, 40), (179, 255, 255))],
    "green": [((40, 100, 30), (85, 255, 255))],
    "blue": [((100, 100, 40), (130, 255, 255))],
}

DRAW_COLORS = {"red": (0, 0, 255), "green": (0, 255, 0), "blue": (255, 0, 0)}


def pixel_to_world(u, v, fx, fy, cx, cy, cam_x, cam_y, z_dist):
    x_w = cam_x - (v - cy) * z_dist / fy
    y_w = cam_y - (u - cx) * z_dist / fx
    return x_w, y_w


def classify_shape(contour):
    peri = cv2.arcLength(contour, True)
    area = cv2.contourArea(contour)
    approx = cv2.approxPolyDP(contour, 0.04 * peri, True)
    circularity = 4.0 * math.pi * area / (peri * peri + 1e-9)
    if len(approx) == 4:
        return "square"
    if circularity > 0.82:
        return "circle"
    return "other"


def object_yaw(contour):
    """Yaw (rad) of the object's edges in the WORLD frame, wrapped to [-45, 45] deg."""
    rect = cv2.minAreaRect(contour)
    box = cv2.boxPoints(rect)
    du, dv = box[1] - box[0]
    # image right = world -y, image down = world -x
    dx_w, dy_w = -dv, -du
    yaw = math.atan2(dy_w, dx_w)
    return (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4


def find_objects(bgr, fx, fy, cx, cy, cam_x, cam_y, cam_z, top_z,
                 ws_center=(-0.45, 0.0), ws_half=0.20,
                 min_area=300, max_area=4000):
    """Returns (list_of_detections, annotated_bgr_image)."""
    z_dist = cam_z - top_z
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    kernel = np.ones((3, 3), np.uint8)
    annotated = bgr.copy()
    detections = []

    for color, ranges in COLOR_RANGES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area or area > max_area:
                continue  # too small = noise, too big = bin walls

            m = cv2.moments(c)
            if m["m00"] == 0:
                continue
            px, py = m["m10"] / m["m00"], m["m01"] / m["m00"]
            x_w, y_w = pixel_to_world(px, py, fx, fy, cx, cy, cam_x, cam_y, z_dist)

            # Ignore anything outside the pick area (e.g. the bins)
            if abs(x_w - ws_center[0]) > ws_half or abs(y_w - ws_center[1]) > ws_half:
                continue

            shape = classify_shape(c)
            yaw = object_yaw(c)
            detections.append({
                "color": color,
                "shape": shape,
                "x": round(x_w, 4),
                "y": round(y_w, 4),
                "z": top_z,
                "yaw": round(yaw, 4),
                "area_px": int(area),
            })

            cv2.drawContours(annotated, [c], -1, DRAW_COLORS[color], 2)
            cv2.circle(annotated, (int(px), int(py)), 3, (255, 255, 255), -1)
            label = f"{color} {shape} ({x_w:.2f},{y_w:.2f})"
            cv2.putText(annotated, label, (int(px) - 40, int(py) - 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)

    return detections, annotated
