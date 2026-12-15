#!/usr/bin/env python3
"""Subscribe to the road-test ROS 2 topics (see ROSBAG_TOPICS.md) and write one
CSV row every 1/20 s with the latest value of each signal.

Meant for rosbag replay, but it also works live (pass --wall-clock).

    # terminal 1 (ROS sourced): replay the bag and publish its clock
    ros2 bag play rosbag2_YYYY_MM_DD-hh_mm_ss --clock 100
    # terminal 2 (ROS sourced): start the logger first or right after
    python3 ros_20hz_logger.py --run <run>      # -> ~/data_acquisition/data/<run>/ros/
    python3 ros_20hz_logger.py -o some/folder

    (run_ros.sh <run> does both: replays <run>/ros/rosbag2_* and logs it.)

Output folder (--run: <run>/ros/, where <run> is a folder under $DRIVE_DATA,
default ~/data_acquisition/data, or a run folder path; -o: any folder; neither:
~/data_acquisition/data/<date-time>/ros/):
    ros_data_20hz.csv          one row per 0.05 s of bag time
    camera_left/<ns>.jpg       every camera frame received, named by its header stamp (ns)
    camera_middle/<ns>.jpg
    camera_right/<ns>.jpg

How values are filled:
  - Timestamp is ROS time in Unix seconds. With `ros2 bag play --clock` (the
    default here: use_sim_time) that is the original recording time, so rows
    land on an exact 0.05 s grid of bag time no matter the playback rate.
  - Each row holds the most recent message on each topic (sample and hold,
    no interpolation). A topic with no message in the last --stale seconds
    (default 1.0) is written as an empty cell, so a sensor that dropped out
    does not look like it is still reporting.
  - Camera columns hold the path of the latest saved JPEG (relative to the
    output folder); JPEGs are written once each, not once per row.
  - Bags recorded before 2026-12-03 use old topic names (/dbw/accel,
    /dbw/brake, /speed_pid/v_mph, ...); those are read into the new columns.
"""
import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import Bool, Float32, String
from sensor_msgs.msg import CompressedImage, Imu
from geometry_msgs.msg import PoseStamped, Vector3Stamped

RATE_HZ = 20.0
STEP_NS = int(1e9 / RATE_HZ)

CAMERAS = ["left", "middle", "right"]

# (column, topic, type, old topic names that feed the same column)
SCALARS = [
    ("/dbw/engaged", "/dbw/engaged", Bool, []),
    ("/dbw/state", "/dbw/state", String, []),
    ("/dbw/status", "/dbw/status", String, []),
    ("/dbw/accel_cmd", "/dbw/accel_cmd", Float32, ["/dbw/accel"]),
    ("/dbw/brake_cmd", "/dbw/brake_cmd", Float32, ["/dbw/brake"]),
    ("/dbw/brake_meas", "/dbw/brake_meas", Float32, ["/dbw/brake_pedal_pos"]),
    ("/dbw/steering_cmd", "/dbw/steering_cmd", Float32, ["/dbw/steering_deg"]),
    ("/dbw/steering_meas", "/dbw/steering_meas", Float32, ["/dbw/steering_angle_deg"]),
    ("/speed_pid/speed_meas", "/speed_pid/speed_meas", Float32, ["/speed_pid/v_mph"]),
    ("/speed_pid/u", "/speed_pid/u", Float32, []),
]

IMU_FIELDS = [
    "angular_velocity/x", "angular_velocity/y", "angular_velocity/z",
    "linear_acceleration/x", "linear_acceleration/y", "linear_acceleration/z",
    "orientation/x", "orientation/y", "orientation/z", "orientation/w",
]
POSE_FIELDS = [
    "pose/orientation/x", "pose/orientation/y", "pose/orientation/z", "pose/orientation/w",
    "pose/position/x", "pose/position/y", "pose/position/z",
]
VEC_FIELDS = ["vector/x", "vector/y", "vector/z"]

# (topic, type, column prefix, fields)
STRUCTS = [
    ("/ouster/imu", Imu, "/ouster/imu/", IMU_FIELDS),
    ("/imu/data", Imu, "imu/data/", IMU_FIELDS),
    ("/gnss_pose", PoseStamped, "/gnss_pose/", POSE_FIELDS),
    ("/filter/positionlla", Vector3Stamped, "/filter/positionlla/", VEC_FIELDS),
    ("/filter/velocity", Vector3Stamped, "/filter/velocity/", VEC_FIELDS),
]

COLUMNS = (
    ["Timestamp"]
    + [f"/bev/camera/{c}/compressed" for c in CAMERAS]
    + [col for col, *_ in SCALARS]
    + [prefix + f for _, _, prefix, fields in STRUCTS for f in fields]
)


def get_field(msg, path):
    for part in path.split("/"):
        msg = getattr(msg, part)
    return msg


def fmt(v):
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, float):
        return "" if math.isnan(v) else repr(v)
    return v


class Logger20Hz(Node):
    def __init__(self, args):
        super().__init__(
            "ros_20hz_logger",
            parameter_overrides=[Parameter("use_sim_time", value=not args.wall_clock)])
        self.args = args
        self.stale_ns = int(args.stale * 1e9)
        os.makedirs(args.output, exist_ok=True)
        for cam in CAMERAS:
            os.makedirs(os.path.join(args.output, f"camera_{cam}"), exist_ok=True)

        self.csv_path = os.path.join(args.output, "ros_data_20hz.csv")
        self.fh = open(self.csv_path, "w", newline="")
        self.writer = csv.writer(self.fh)
        self.writer.writerow(COLUMNS)

        # column -> (value, receive time ns in ROS time)
        self.latest = {}
        self.counts = {}
        self.rows = 0
        self.next_ns = None
        self.got_any = False
        self.last_now = 0
        self.last_advance_wall = time.monotonic()

        # BEST_EFFORT subscribers accept both reliable and best-effort publishers.
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)

        for cam in CAMERAS:
            topic = f"/bev/camera/{cam}/compressed"
            self.create_subscription(
                CompressedImage, topic,
                lambda m, cam=cam, topic=topic: self.on_camera(m, cam, topic), qos)

        for col, topic, typ, old in SCALARS:
            for t in [topic] + old:
                self.create_subscription(
                    typ, t, lambda m, col=col, t=t: self.store(t, {col: m.data}), qos)

        for topic, typ, prefix, fields in STRUCTS:
            self.create_subscription(
                typ, topic,
                lambda m, topic=topic, prefix=prefix, fields=fields: self.store(
                    topic, {prefix + f: float(get_field(m, f)) for f in fields}), qos)

        # Poll ROS time from a steady wall timer so this works with sim time too.
        self.create_timer(0.01, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(5.0, self.report, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f"writing {self.csv_path} at {RATE_HZ:g} Hz "
            f"({'wall clock' if args.wall_clock else 'sim time: play the bag with --clock'})")

    # ---------- callbacks ----------
    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def store(self, topic, values):
        t = self.now_ns()
        for k, v in values.items():
            self.latest[k] = (v, t)
        self.counts[topic] = self.counts.get(topic, 0) + 1
        self.got_any = True

    def on_camera(self, msg, cam, topic):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp == 0:
            stamp = self.now_ns()
        ext = "png" if "png" in msg.format.lower() else "jpg"
        rel = os.path.join(f"camera_{cam}", f"{stamp}.{ext}")
        if not self.args.no_images:
            with open(os.path.join(self.args.output, rel), "wb") as f:
                f.write(bytes(msg.data))
        self.store(topic, {topic: rel})

    def tick(self):
        now = self.now_ns()
        if now == 0:                       # sim time and no /clock yet
            return
        if self.next_ns is None or now < self.next_ns - 1_000_000_000:
            # first tick, or time jumped back (bag restarted / looped)
            self.next_ns = -(-now // STEP_NS) * STEP_NS
            if self.rows:
                self.get_logger().warn("ROS time jumped backwards; continuing on the new time")
        if now - self.next_ns > 1_000_000_000:
            # time jumped forward (bag paused-and-skipped, gap); don't flood rows
            self.next_ns = (now // STEP_NS) * STEP_NS
        while self.next_ns <= now:
            self.write_row(self.next_ns)
            self.next_ns += STEP_NS

        if now != self.last_now:
            self.last_now = now
            self.last_advance_wall = time.monotonic()
        elif (self.args.stop_after_idle and self.rows
                and time.monotonic() - self.last_advance_wall > self.args.stop_after_idle):
            self.get_logger().info(
                f"ROS time has not moved for {self.args.stop_after_idle:g} s (bag ended?), stopping")
            raise SystemExit

    def write_row(self, t_ns):
        row = [f"{t_ns / 1e9:.2f}"]
        for col in COLUMNS[1:]:
            v = self.latest.get(col)
            if v is None or (self.stale_ns and t_ns - v[1] > self.stale_ns):
                row.append("")
            else:
                row.append(fmt(v[0]))
        self.writer.writerow(row)
        self.rows += 1
        if self.rows % RATE_HZ == 0:
            self.fh.flush()

    def report(self):
        if not self.got_any:
            self.get_logger().info("waiting for messages / /clock ...")
            return
        self.get_logger().info(f"{self.rows} rows; msgs: " + ", ".join(
            f"{k}={v}" for k, v in sorted(self.counts.items())))

    def close(self):
        self.fh.flush()
        self.fh.close()
        missing = [t for t in [f"/bev/camera/{c}/compressed" for c in CAMERAS]
                   + [s[1] for s in SCALARS] + [s[0] for s in STRUCTS]
                   if self.counts.get(t, 0) == 0
                   and not any(self.counts.get(o, 0) for s in SCALARS if s[1] == t for o in s[3])]
        print(f"\nwrote {self.rows} rows to {self.csv_path}")
        print("messages per topic: " + ", ".join(f"{k}={v}" for k, v in sorted(self.counts.items())))
        if missing:
            print("no messages on: " + ", ".join(missing) + " (columns left empty)")


DATA_ROOT = os.path.expanduser(os.environ.get("DRIVE_DATA", "~/data_acquisition/data"))


def run_dir(run):
    """Run name (folder under DATA_ROOT) or path to a run folder."""
    path = os.path.expanduser(run)
    if os.sep not in run and not os.path.isdir(path):
        path = os.path.join(DATA_ROOT, run)
    if not os.path.isdir(path):
        sys.exit(f"run folder not found: {path}")
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", help="run name under $DRIVE_DATA (~/data_acquisition/data) or run folder; "
                                  "output goes to <run>/ros/")
    ap.add_argument("-o", "--output",
                    help="output folder (default: <run>/ros/, else ~/data_acquisition/data/<date-time>/ros/)")
    ap.add_argument("--stale", type=float, default=1.0,
                    help="blank a column if its topic is older than this many seconds (0 = never)")
    ap.add_argument("--wall-clock", action="store_true",
                    help="use the PC clock instead of /clock (live topics, or a bag played without --clock)")
    ap.add_argument("--no-images", action="store_true",
                    help="don't write camera JPEGs (camera columns still name the frame)")
    ap.add_argument("--stop-after-idle", type=float, default=0.0,
                    help="exit once ROS time has stopped advancing for this many seconds, "
                         "i.e. the bag finished (0 = run until Ctrl-C)")
    args, ros_args = ap.parse_known_args()
    if not args.output:
        run = run_dir(args.run) if args.run else os.path.join(
            DATA_ROOT, datetime.now().strftime("%Y-%m-%d_%H-%M-%S"))
        args.output = os.path.join(run, "ros")

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = Logger20Hz(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
