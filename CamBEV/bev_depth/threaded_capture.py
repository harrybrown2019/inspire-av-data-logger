"""One capture thread per camera, so the raw camera topics run at the cameras' own rate.

Before this, the BEV grabbed one frame per camera per processing loop (~8 FPS with the
detector + depth models), so /bev/camera/<name>/compressed only got ~8 Hz. Now each camera has
a thread that grabs continuously and publishes every frame as soon as it is captured; the
BEV loop just takes the newest frame of each camera when it is ready for the next one.

Published images are the camera's own capture, before any detection / depth / drawing:
with an MJPG camera the JPEG bytes the camera sent are published unchanged (no decode or
re-encode), stamped with the time the frame was grabbed. Only the BEV's copy is decoded,
and only when the BEV actually uses that frame.
"""
from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING

import cv2
import numpy as np

if TYPE_CHECKING:
    from .camera_publisher import CameraPublisher

MAX_CONSECUTIVE_FAILURES = 30   # ~1-1.5 s of failed grabs -> report the camera as lost


def _is_raw_jpeg(frame: np.ndarray) -> bool:
    """With CAP_PROP_CONVERT_RGB=0 and MJPG, OpenCV returns the JPEG as a 1xN uint8 array."""
    return frame.ndim == 2 and frame.shape[0] == 1 and frame.size > 3 \
        and frame[0, 0] == 0xFF and frame[0, 1] == 0xD8


class _CameraThread:
    def __init__(self, name: str, capture: cv2.VideoCapture, cond: threading.Condition,
                 publisher: "CameraPublisher | None"):
        self.name = name
        self.capture = capture
        self._cond = cond
        self._publisher = publisher
        self.seq = 0                  # frames captured so far
        self.frame: np.ndarray | None = None   # raw JPEG (1xN) or BGR
        self.stamp_ns = 0
        self.error: str | None = None
        self._running = True
        self.thread = threading.Thread(target=self._run, name=f"capture_{name}", daemon=True)
        self.thread.start()

    def _run(self) -> None:
        failures = 0
        while self._running:
            ok = self.capture.grab()
            stamp_ns = time.time_ns()
            frame = None
            if ok:
                ok, frame = self.capture.retrieve()
            if not ok or frame is None:
                failures += 1
                if failures >= MAX_CONSECUTIVE_FAILURES:
                    with self._cond:
                        self.error = f"Failed to grab frames from {self.name}"
                        self._cond.notify_all()
                    return
                time.sleep(0.01)
                continue
            failures = 0
            if self._publisher is not None:
                self._publisher.publish_capture(self.name, stamp_ns, frame)
            with self._cond:
                self.frame = frame
                self.stamp_ns = stamp_ns
                self.seq += 1
                self._cond.notify_all()

    def stop(self) -> None:
        self._running = False


class ThreadedCameras:
    """Start a capture thread per camera; next_frames() returns the newest frame of each."""

    def __init__(self, cameras: list, publisher: "CameraPublisher | None" = None):
        self._cond = threading.Condition()
        self._threads = [
            _CameraThread(cam.spec.name, cam.capture, self._cond, publisher) for cam in cameras
        ]
        self._used_seq = {t.name: 0 for t in self._threads}

    def next_frames(self, timeout: float = 3.0) -> tuple[dict[str, np.ndarray], dict[str, int]]:
        """Wait until every camera has a frame the BEV has not used yet, then return them
        (BGR, decoded here) with their capture stamps (ns since the epoch)."""
        deadline = time.monotonic() + timeout
        with self._cond:
            while True:
                for t in self._threads:
                    if t.error:
                        raise RuntimeError(t.error)
                if all(t.seq > self._used_seq[t.name] for t in self._threads):
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    stuck = [t.name for t in self._threads if t.seq <= self._used_seq[t.name]]
                    raise RuntimeError(f"No new frame from {', '.join(stuck)} for {timeout:.0f} s")
                self._cond.wait(remaining)
            latest = {t.name: (t.frame, t.stamp_ns) for t in self._threads}
            for t in self._threads:
                self._used_seq[t.name] = t.seq

        frames: dict[str, np.ndarray] = {}
        stamps: dict[str, int] = {}
        for name, (frame, stamp_ns) in latest.items():
            if _is_raw_jpeg(frame):
                frame = cv2.imdecode(frame.reshape(-1), cv2.IMREAD_COLOR)
                if frame is None:
                    raise RuntimeError(f"Could not decode a JPEG frame from {name}")
            frames[name] = frame
            stamps[name] = stamp_ns
        return frames, stamps

    @property
    def counts(self) -> dict[str, int]:
        return {t.name: t.seq for t in self._threads}

    def close(self) -> None:
        for t in self._threads:
            t.stop()
        for t in self._threads:
            t.thread.join(timeout=1.0)
