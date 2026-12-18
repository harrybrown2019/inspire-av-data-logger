"""Predicted vehicle trajectory on the BEV from the measured steering-wheel angle.

Steering source (car_serial.py --ros, both carry the same CAN 0x002 angle, degrees):
  /dbw/status              String   the `ang 12.3` field of the ESP32 status line (2 Hz)
  /dbw/steering_meas  Float32  same angle from the $T telemetry          (20 Hz)
The freshest of the two is used. Sign: + = right turn (the DBW convention; bev_bridge's
hardware.json maps a ROS left-positive road angle with steer_sign -1, verified 2026-10-14).

Model: kinematic bicycle about the rear axle.
  road-wheel angle  delta = steering-wheel angle / steer_ratio
  curvature         k     = tan(delta) / wheelbase
The rear-axle path is a circular arc; the two side lines are offset by +-width/2.

Config (optional `trajectory:` block in the BEV yaml; defaults = 2025 Nissan Leaf SV Plus):
  trajectory:
    enabled: true
    steer_ratio: 17.0
    wheelbase_m: 2.70              # 106.3 in
    width_m: 1.79                  # 70.5 in body width (mirrors folded)
    rear_axle_behind_origin_m: 1.1 # BEV origin -> rear axle; estimate from the drawn ego box
    length_m: 25.0                 # arc length drawn
    steer_sign: 1                  # +1: + angle = right turn
    stale_s: 1.0                   # hide the path if no angle for this long
    status_topic: /dbw/status
    angle_topic: /dbw/steering_meas   # "" to use /dbw/status only
    obstacle_classes: [person, car, truck, bus, motorcycle, stop sign]   # only these count as "in the path"
    obstacle_topic: /bev/path_obstacle       # std_msgs/Bool, published every BEV frame

Path obstacle: every frame, fused detections of obstacle_classes whose BEV point lies
inside the purple box are listed; /bev/path_obstacle gets True if there is any (route_speed.py
caps its target speed on it) and the box is drawn red. With no steering angle (car_serial not
running, or older than stale_s) the angle is assumed to be 0 deg: a straight box is drawn and
checked, and the corner text says "assumed".
"""
from __future__ import annotations

import math
import re
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml

_ANG_RE = re.compile(r"\bang\s+([+-]?\d+(?:\.\d+)?)")

COLOR_CENTER = (180, 0, 180)   # BGR magenta (not used by detections or camera arrows)
COLOR_EDGE = (200, 120, 200)
COLOR_OCCUPIED = (0, 0, 230)   # BGR red: an obstacle class is inside the box
EGO_BOX_FRONT_PX = 12          # render.render_bev draws the ego box front edge 12 px above the origin


@dataclass(frozen=True)
class TrajectoryConfig:
    enabled: bool = True
    steer_ratio: float = 17.0
    wheelbase_m: float = 2.70
    width_m: float = 1.79
    rear_axle_behind_origin_m: float = 1.1
    length_m: float = 25.0
    steer_sign: int = 1
    stale_s: float = 1.0
    status_topic: str = "/dbw/status"
    angle_topic: str = "/dbw/steering_meas"
    obstacle_classes: tuple = ("person", "car", "truck", "bus", "motorcycle", "stop sign")
    obstacle_topic: str = "/bev/path_obstacle"


def load_trajectory_config(config_path: str | Path) -> TrajectoryConfig:
    with open(config_path, encoding="utf-8") as f:
        raw = (yaml.safe_load(f) or {}).get("trajectory") or {}
    fields = TrajectoryConfig.__dataclass_fields__
    unknown = set(raw) - set(fields)
    if unknown:
        raise ValueError(f"unknown trajectory keys: {sorted(unknown)}")
    if "obstacle_classes" in raw:
        raw["obstacle_classes"] = tuple(str(c) for c in raw["obstacle_classes"])
    cfg = TrajectoryConfig(**raw)
    if cfg.steer_ratio <= 0 or cfg.wheelbase_m <= 0 or cfg.length_m <= 0 or cfg.steer_sign not in (-1, 1):
        raise ValueError("trajectory: steer_ratio, wheelbase_m, length_m must be > 0; steer_sign +-1")
    return cfg


class SteeringListener:
    """Background ROS 2 subscriber holding the latest steering-wheel angle (deg)."""

    def __init__(self, cfg: TrajectoryConfig):
        self.cfg = cfg
        self.angle_deg: float | None = None
        self.stamp = 0.0
        self.error: str | None = None
        self._lock = threading.Lock()
        self._context = None
        self._executor = None
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from std_msgs.msg import Bool, Float32, String
        except ImportError as exc:  # ROS not sourced
            self.error = f"rclpy unavailable ({exc}); source /opt/ros/jazzy/setup.bash"
            return
        self._context = Context()
        rclpy.init(context=self._context)
        self._node = rclpy.create_node("bev_steering_trajectory", context=self._context)
        self._node.create_subscription(String, cfg.status_topic, self._on_status, 10)
        if cfg.angle_topic:
            self._node.create_subscription(Float32, cfg.angle_topic, lambda m: self._set(m.data), 10)
        self._bool_type = Bool
        self._obstacle_pub = self._node.create_publisher(Bool, cfg.obstacle_topic, 10)
        self._last_occupied: bool | None = None
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        try:
            self._executor.spin()
        except Exception:  # context shut down while spinning
            pass

    def _on_status(self, msg):
        m = _ANG_RE.search(msg.data)
        if m:
            self._set(float(m.group(1)))

    def _set(self, value: float):
        if math.isfinite(value):
            with self._lock:
                self.angle_deg, self.stamp = float(value), time.monotonic()

    def latest(self) -> float | None:
        """Steering-wheel angle in deg, or None if missing / older than stale_s."""
        with self._lock:
            if self.angle_deg is None or time.monotonic() - self.stamp > self.cfg.stale_s:
                return None
            return self.angle_deg

    def publish_obstacle(self, hits: list | None):
        """Publish whether any obstacle is inside the box; None (no box) publishes nothing."""
        if self._context is None or hits is None:
            return
        try:
            self._obstacle_pub.publish(self._bool_type(data=bool(hits)))
        except Exception:
            return
        occupied = bool(hits)
        if occupied != self._last_occupied:             # log only on change
            desc = ", ".join(f"{name} {z:.1f}m" for name, z in hits)
            print(f"[path obstacle] {'IN BOX: ' + desc if occupied else 'box clear'}", flush=True)
            self._last_occupied = occupied

    def close(self):
        if self._context is None:
            return
        try:
            self._executor.shutdown()
            self._node.destroy_node()
            self._context.try_shutdown()
        except Exception:
            pass


def trajectory_points(steer_wheel_deg: float, cfg: TrajectoryConfig, start_ahead_m: float = 0.0,
                      step_m: float = 0.25):
    """Path of the front-bumper point plus left/right edge lines, in ego metres (x right, z forward).

    The car turns about the rear axle (bicycle model); the drawn point sits
    d = rear_axle_behind_origin_m + start_ahead_m ahead of the rear axle along the heading,
    so the path starts at the bumper (z = start_ahead_m) and swings like the car's front end.
    """
    delta = math.radians(cfg.steer_sign * steer_wheel_deg / cfg.steer_ratio)
    k = math.tan(delta) / cfg.wheelbase_m
    z0 = -cfg.rear_axle_behind_origin_m
    d = cfg.rear_axle_behind_origin_m + start_ahead_m          # rear axle -> bumper
    half = cfg.width_m / 2.0
    center, left, right = [], [], []
    n = int(math.ceil(cfg.length_m / step_m))
    for i in range(n + 1):
        s = i * step_m
        th = k * s                                   # heading, + = rotated toward +x (right)
        if abs(k) < 1e-6:
            x, z = 0.0, s
        else:
            x, z = (1.0 - math.cos(th)) / k, math.sin(th) / k
        x, z = x + d * math.sin(th), z + z0 + d * math.cos(th)   # rear axle -> bumper along heading
        nx, nz = math.cos(th), -math.sin(th)         # unit normal pointing right
        center.append((x, z))
        left.append((x - half * nx, z - half * nz))
        right.append((x + half * nx, z + half * nz))
    return center, left, right, delta


def box_outline(steer_wheel_deg: float, bev, cfg: TrajectoryConfig):
    """The purple box (closed outline) and centre line in ego metres, starting at the bumper."""
    bumper_m = EGO_BOX_FRONT_PX / bev.pixels_per_meter
    center, left, right, delta = trajectory_points(steer_wheel_deg, cfg, start_ahead_m=bumper_m)
    return left + right[::-1], center, delta


def path_obstacles(steer_wheel_deg: float | None, bev, cfg: TrajectoryConfig, detections) -> list | None:
    """[(class_name, forward_m), ...] of obstacle-class detections inside the box; None if no angle."""
    if steer_wheel_deg is None:
        return None
    outline, _, _ = box_outline(steer_wheel_deg, bev, cfg)
    contour = np.array(outline, dtype=np.float32).reshape(-1, 1, 2)
    hits = []
    for item in detections:
        name = item.detection.class_name
        if name not in cfg.obstacle_classes or item.x_m_lateral is None or item.z_m_forward is None:
            continue
        if cv2.pointPolygonTest(contour, (float(item.x_m_lateral), float(item.z_m_forward)), False) >= 0:
            hits.append((name, float(item.z_m_forward)))
    return sorted(hits, key=lambda h: h[1])


def _to_px(points, bev) -> np.ndarray:
    half_w = bev.lateral_range_m / 2.0
    ppm = bev.pixels_per_meter
    return np.array(
        [[round((x + half_w) * ppm), round((bev.forward_range_m - z) * ppm)] for x, z in points],
        dtype=np.int32,
    ).reshape(-1, 1, 2)                               # cv2.polylines clips to the image


def draw_trajectory(bev_image: np.ndarray, bev, cfg: TrajectoryConfig, steer_wheel_deg: float | None,
                    note: str | None = None, occupied: bool = False, assumed: bool = False) -> np.ndarray:
    """assumed=True: steer_wheel_deg is a stand-in (0 deg) because no /dbw angle arrived."""
    result = bev_image
    if steer_wheel_deg is None:
        text = note or "steer: no /dbw angle"
        _put_top_right(result, text, (90, 90, 90))
        return result
    # Starts at the front edge of the ego box drawn by render.render_bev (12 px ahead of the origin).
    # Side lines joined by a start line and an end line into one closed outline (a "box" along the arc).
    outline, center, delta = box_outline(steer_wheel_deg, bev, cfg)
    edge_color = COLOR_OCCUPIED if occupied else COLOR_EDGE
    cv2.polylines(result, [_to_px(outline, bev)], True, edge_color, 2 if occupied else 1, cv2.LINE_AA)
    cv2.polylines(result, [_to_px(center, bev)], False, COLOR_CENTER, 2, cv2.LINE_AA)
    if assumed:
        _put_top_right(result, f"steer {steer_wheel_deg:+.0f} (assumed: {note or 'no /dbw angle'})", (90, 90, 90))
    else:
        _put_top_right(result, f"steer {steer_wheel_deg:+.0f} deg (wheel {math.degrees(delta):+.1f})", COLOR_CENTER)
    return result


def _put_top_right(image: np.ndarray, text: str, color) -> None:
    (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.35, 1)
    cv2.putText(image, text, (max(2, image.shape[1] - tw - 4), 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                color, 1, cv2.LINE_AA)
