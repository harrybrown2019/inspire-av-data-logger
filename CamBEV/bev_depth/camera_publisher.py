"""Publish the BEV's raw camera frames on ROS 2 so they can be recorded in a rosbag.

The BEV owns the three V4L2 cameras (only one process can stream a camera), so this is
the only way to get camera images into a bag while the BEV runs. Topics:
  /bev/camera/<name>/compressed   sensor_msgs/CompressedImage, JPEG, frame_id camera_<name>
(<name> = left / middle / right from the BEV yaml). image_transport's compressed format, so
`ros2 run image_view ...` / rqt / Foxglove can show them.

Raw capture (normal BEV use, see threaded_capture.py): each camera's capture thread calls
publish_capture() for every frame, at the camera's own rate, before any detection / depth /
drawing. MJPG frames are published as the exact JPEG bytes the camera sent.

publish() is the older path, still used for non-camera sources (video files): one frame set per
BEV loop. Cost control: JPEG encoding runs on a background thread holding only the newest frame set
(an older one not yet encoded is dropped), so the BEV loop never waits. With no subscriber
(nothing recording or viewing) nothing is encoded at all.
"""
from __future__ import annotations

import threading

import cv2
import numpy as np


class CameraPublisher:
    def __init__(self, names: list[str], topic_prefix: str = "/bev/camera", jpeg_quality: int = 80):
        self.error: str | None = None
        self._context = None
        self._quality = int(jpeg_quality)
        self._cond = threading.Condition()
        self._pending: tuple[int, int, dict[str, np.ndarray]] | None = None
        self._running = False
        self.published = 0
        self.dropped = 0
        self.published_per_camera: dict[str, int] = {}
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import CompressedImage
        except ImportError as exc:  # ROS not sourced
            self.error = f"rclpy unavailable ({exc}); source /opt/ros/jazzy/setup.bash"
            return
        self._msg_type = CompressedImage
        self._context = Context()
        rclpy.init(context=self._context)
        self._node = rclpy.create_node("bev_camera_publisher", context=self._context)
        # Best-effort sensor QoS: a slow subscriber never back-pressures the BEV.
        # (ros2 bag record adapts to the publisher's QoS automatically.)
        self._pubs = {
            name: self._node.create_publisher(CompressedImage, f"{topic_prefix}/{name}/compressed",
                                              qos_profile_sensor_data)
            for name in names
        }
        self.topics = [p.topic_name for p in self._pubs.values()]
        self._running = True
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def publish_capture(self, name: str, stamp_ns: int, frame: np.ndarray) -> None:
        """Publish one camera's capture right away, from that camera's capture thread.

        A raw MJPG capture (1xN uint8, as OpenCV returns it with CAP_PROP_CONVERT_RGB=0) is
        published byte for byte, exactly as the camera sent it. A BGR frame (YUYV cameras)
        is JPEG-encoded here first. Nothing is done while nobody subscribes."""
        pub = self._pubs.get(name) if self._running else None
        if pub is None or pub.get_subscription_count() == 0:
            return
        if frame.ndim == 2 and frame.shape[0] == 1:
            data = frame.tobytes()
        else:
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self._quality])
            if not ok:
                return
            data = buf.tobytes()
        msg = self._msg_type()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(stamp_ns), 1_000_000_000)
        msg.header.frame_id = f"camera_{name}"
        msg.format = "jpeg"
        msg.data = data
        try:
            pub.publish(msg)
        except Exception:  # context shut down
            return
        self.published_per_camera[name] = self.published_per_camera.get(name, 0) + 1

    def publish(self, frames: dict[str, np.ndarray]) -> None:
        """Queue one synchronized frame set (BGR). Never blocks; stamps with the capture time."""
        if not self._running:
            return
        if not any(p.get_subscription_count() for p in self._pubs.values()):
            return
        sec, nsec = self._node.get_clock().now().seconds_nanoseconds()
        with self._cond:
            if self._pending is not None:
                self.dropped += 1
            # The BEV draws on its own copies (draw_annotated_frame copies), so the raw frames are
            # not modified after this point; no copy needed.
            self._pending = (sec, nsec, dict(frames))
            self._cond.notify()

    def _worker(self) -> None:
        params = [int(cv2.IMWRITE_JPEG_QUALITY), self._quality]
        while True:
            with self._cond:
                while self._running and self._pending is None:
                    self._cond.wait()
                if not self._running:
                    return
                sec, nsec, frames = self._pending
                self._pending = None
            for name, frame in frames.items():
                pub = self._pubs.get(name)
                if pub is None or pub.get_subscription_count() == 0:
                    continue
                ok, buf = cv2.imencode(".jpg", frame, params)
                if not ok:
                    continue
                msg = self._msg_type()
                msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nsec
                msg.header.frame_id = f"camera_{name}"
                msg.format = "jpeg"
                msg.data = buf.tobytes()
                try:
                    pub.publish(msg)
                except Exception:  # context shut down
                    return
            self.published += 1

    def close(self) -> None:
        if self._context is None:
            return
        with self._cond:
            self._running = False
            self._cond.notify()
        self._thread.join(timeout=1.0)
        try:
            self._node.destroy_node()
            self._context.try_shutdown()
        except Exception:
            pass
