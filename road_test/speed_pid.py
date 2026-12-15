#!/usr/bin/env python3
"""PI speed controller: GPS speed -> /dbw/accel_cmd + /dbw/brake_cmd for car_serial.py.

Runs next to the other two nodes:
    ros2 launch xsens_mti_ros2_driver xsens_mti_node.launch.py   # publishes /filter/velocity
    python3 car_serial.py --ros                                  # ROS 2 -> ESP32 bridge
    python3 speed_pid.py --ros-args -p v_target:=5.0             # this node (mph)

Then engage as usual (publish /dbw/engage True). This node only writes the
pedals; steering still comes from whatever publishes /dbw/steering_cmd.

Topics:
    subscribed  /filter/velocity          Vector3Stamped  Xsens ENU velocity, m/s
                /dbw/engaged              Bool            relays ON (from car_serial.py)
                /speed_pid/target_mph     Float32         new target speed, mph
    published   /dbw/accel_cmd                Float32         0..accel_max
                /dbw/brake_cmd                Float32         0..brake_max
                /dbw/engage               Bool            False when GPS speed goes stale
                /speed_pid/speed_meas          Float32         measured speed, mph (for plotting)
                /speed_pid/u              Float32         PID output

Change the target at runtime with either
    ros2 topic pub --once /speed_pid/target_mph std_msgs/msg/Float32 "{data: 8.0}"
    ros2 param set /speed_pid v_target 8.0
The PID itself runs in m/s (same as /filter/velocity); only the target and
/speed_pid/speed_meas are in mph.

Two control modes (parameter control_mode; console `mode pid` / `mode manual`):
    pid     speed PID to v_target (typed with `s`, or from route_speed.py)   [default]
    manual  constant pedal positions: manual_accel_pct OR manual_brake_pct (console `ap` / `bp`);
            setting one sets the other to 0. Still capped by accel_max_pct / brake_max_pct, and the
            throttle still rises through accel_rate + step-and-hold (the Leaf cuts a jumping throttle).
            Brake applies at once and releases the throttle.
Safety: changing the mode sets v_target 0 and both manual pedals 0; a disengage sets the manual
pedals 0 (the PID target is kept, as before). GPS loss disengages in both modes.
The node writes its state to /tmp/speed_pid_state.json (2 Hz) for the GUI.
"""

import json
import math
import os
import time

import rclpy
import rclpy.executors
from geometry_msgs.msg import Vector3Stamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

MPH_TO_MPS = 0.44704
MODES = ("pid", "manual")
STATE_FILE = os.environ.get("SPEED_PID_STATE", "/tmp/speed_pid_state.json")   # read by the data logger GUI


class SpeedPID:
    """Same logic as the reference C++ PID(): P term + clamped integrator."""

    def __init__(self, dt=0.05, p_gain=0.02, i_gain=0.02):
        self.dt = dt
        self.p_gain = p_gain
        self.i_gain = i_gain
        self.P_term = 0.0
        self.I_term = 0.0

    def reset(self):
        self.P_term = 0.0
        self.I_term = 0.0

    def __call__(self, v_raw, v_target, u_max=0.2, u_min=-0.5, hold_up=False):
        """u_max / u_min: pedal caps as fractions (accel_max_pct/100, -brake_max_pct/100).

        The integrator is clamped to the same caps. It used to be fixed at +0.2, so at
        steady state (P -> 0) the throttle could never hold more than 20 % pedal,
        whatever accel_max_pct or the target speed was.

        hold_up: anti-windup -- the throttle actually applied is being held back (rate
        limit or accel cap), so don't let the integrator keep growing upward.
        """
        v_error = v_target - v_raw
        self.P_term = self.p_gain * v_error
        if not (hold_up and v_error > 0.0):
            self.I_term = max(u_min / self.i_gain, min(u_max / self.i_gain, self.I_term + v_error * self.dt))
        return self.P_term + self.i_gain * self.I_term


def pedals(u, accel_max_pct=20.0, brake_max_pct=30.0):
    """u -> (accel, brake) in car_serial.py's 0..1 units.

    Reference: brakeCmd = constrain(-u*100, 0, 50); accelCmd = constrain(u*100, 0, 20)  [percent]
    Brake is capped at 30% here (not 50%) to avoid abrupt braking.
    """
    brake_pct = max(0.0, min(brake_max_pct, -u * 100.0))
    accel_pct = max(0.0, min(accel_max_pct, u * 100.0))
    return accel_pct / 100.0, brake_pct / 100.0


class SpeedPIDNode(Node):
    def __init__(self):
        super().__init__("speed_pid")
        any_num = ParameterDescriptor(dynamic_typing=True)   # accept 5 as well as 5.0
        self.declare_parameter("v_target", 0.0, any_num)      # mph
        self.declare_parameter("dt", 0.05, any_num)           # s, control-loop + publish period (0.05 = 20 Hz; was 0.03)
        self.declare_parameter("p_gain", 0.02, any_num)       # 11-02: back to 0.02 (0.01 used 10-31..11-02)
        self.declare_parameter("i_gain", 0.02, any_num)
        self.declare_parameter("accel_max_pct", 20.0, any_num)
        self.declare_parameter("brake_max_pct", 30.0, any_num)  # % pedal; reference used 50
        self.declare_parameter("gps_timeout", 0.3, any_num)   # s without /filter/velocity -> disengage
        # The Leaf cuts the throttle (~1 s, no warning light) when the DBW pedal signal
        # jumps or climbs fast: the old PID stepped to ~0.4 at engage and rose ~0.25/s.
        # Hand-published slow steps (~0.025-0.05/s) were accepted. Release is faster.
        self.declare_parameter("accel_rate", 0.06, any_num)       # max throttle RISE, pedal fraction / s (11-02: 0.03 -> 0.06)
        self.declare_parameter("accel_down_rate", 0.30, any_num)  # max throttle FALL, pedal fraction / s
        # Step-and-hold (Q27-Q29): the Leaf locks out a throttle that changes every tick (PID ramp, or a
        # 0.001-per-50-ms staircase), but follows the same average rate as +0.03 jumps held 1 s.
        # The published throttle therefore only RISES in accel_step jumps, at most once per accel_hold_s.
        # Small falls also wait for the hold; full release, braking, a cap cut or a drop of >= 2 steps
        # apply at once. accel_step 0 = old smooth output.
        self.declare_parameter("accel_step", 0.03, any_num)       # pedal fraction per jump, 0 = off
        self.declare_parameter("accel_hold_s", 1.0, any_num)      # s, min time between upward jumps
        self.declare_parameter("control_mode", "pid")              # pid | manual
        self.declare_parameter("manual_accel_pct", 0.0, any_num)   # manual mode: constant throttle, %
        self.declare_parameter("manual_brake_pct", 0.0, any_num)   # manual mode: constant brake, %

        p = lambda name: self.get_parameter(name).value
        self.v_target = float(p("v_target")) * MPH_TO_MPS  # stored in m/s
        self.pid = SpeedPID(float(p("dt")), float(p("p_gain")), float(p("i_gain")))
        self.accel_max_pct = float(p("accel_max_pct"))
        self.brake_max_pct = float(p("brake_max_pct"))
        self.gps_timeout = float(p("gps_timeout"))
        self.accel_rate = float(p("accel_rate"))
        self.accel_down_rate = float(p("accel_down_rate"))
        self.accel_step = float(p("accel_step"))
        self.accel_hold_s = float(p("accel_hold_s"))
        self.mode = str(p("control_mode")).lower()
        if self.mode not in MODES:
            raise SystemExit(f"control_mode must be one of {MODES}")
        self.manual_accel_pct = 0.0                # always start with no manual pedal
        self.manual_brake_pct = 0.0
        self.add_on_set_parameters_callback(self.on_params)

        self.v_raw = None
        self.t_vel = 0.0
        self.engaged = False
        self.gps_ok = False
        self.accel_out = 0.0          # throttle actually published (rate-limited), starts at 0 every engage
        self.accel_held = False       # last step: applied throttle < what the PID wanted
        self.accel_pub = 0.0          # step-and-hold output actually published
        self.t_pub_up = 0.0           # monotonic time of the last published change
        self.t_step = time.monotonic()

        self.pub_accel = self.create_publisher(Float32, "/dbw/accel_cmd", 10)
        self.pub_brake = self.create_publisher(Float32, "/dbw/brake_cmd", 10)
        self.pub_engage = self.create_publisher(Bool, "/dbw/engage", 10)
        self.pub_vmph = self.create_publisher(Float32, "/speed_pid/speed_meas", 10)
        self.pub_u = self.create_publisher(Float32, "/speed_pid/u", 10)
        self.create_subscription(Vector3Stamped, "/filter/velocity", self.on_velocity, 10)
        self.create_subscription(Bool, "/dbw/engaged", self.on_engaged, 10)
        self.create_subscription(Float32, "/speed_pid/target_mph", self.on_target, 10)
        self.create_timer(self.pid.dt, self.step)
        self.create_timer(0.5, self.write_state)
        self.get_logger().info(f"speed PID up: mode {self.mode}, target {self.v_target / MPH_TO_MPS:.1f} mph, dt {self.pid.dt} s, "
                               f"kp {self.pid.p_gain}, ki {self.pid.i_gain}, "
                               f"throttle rate +{self.accel_rate}/-{self.accel_down_rate} per s, "
                               f"step {self.accel_step} / hold {self.accel_hold_s} s")

    # ---- inputs ----
    def on_velocity(self, msg):
        v = msg.vector
        if math.isfinite(v.x) and math.isfinite(v.y):
            self.v_raw = math.hypot(v.x, v.y)            # horizontal ground speed, m/s
            self.t_vel = time.monotonic()

    def on_engaged(self, msg):
        if msg.data != self.engaged:
            self.pid.reset()                              # no integrator wind-up carried across engage
            self.accel_out = 0.0                          # throttle always ramps up from 0 after engage
            self.accel_pub = 0.0
            if not msg.data and (self.manual_accel_pct or self.manual_brake_pct):
                # manual pedals never come back by themselves after a re-engage (the PID target does,
                # as before: after an override, `e` resumes the same target speed)
                self.manual_accel_pct = self.manual_brake_pct = 0.0
                self.get_logger().info("disengaged: manual pedals set to 0")
            self.get_logger().info((f"DBW engaged -- {self.mode} mode active" if msg.data else "DBW disengaged")
                                   + self.describe())
        self.engaged = msg.data

    def describe(self):
        if self.mode == "pid":
            return f"  [mode pid, target {self.v_target / MPH_TO_MPS:.1f} mph]"
        return f"  [mode manual, accel {self.manual_accel_pct:g} %, brake {self.manual_brake_pct:g} %]"

    def zero_commands(self, why):
        """Target 0 mph and both manual pedals 0 (mode change / disengage)."""
        if self.v_target or self.manual_accel_pct or self.manual_brake_pct:
            self.get_logger().info(f"{why}: target 0 mph, manual pedals 0")
        self.v_target = 0.0
        self.manual_accel_pct = 0.0
        self.manual_brake_pct = 0.0
        self.pid.reset()

    def on_target(self, msg):
        if math.isfinite(msg.data) and msg.data >= 0.0 and self.mode == "pid":   # route_speed.py: PID mode only
            self.set_target_mph(msg.data)

    def set_target_mph(self, mph):
        self.v_target = float(mph) * MPH_TO_MPS
        self.get_logger().info(f"target {float(mph):.1f} mph ({self.v_target:.2f} m/s)")

    def on_params(self, params):
        for prm in params:
            if prm.name in ("v_target", "p_gain", "i_gain", "accel_max_pct", "brake_max_pct",
                            "accel_rate", "accel_down_rate", "accel_step", "accel_hold_s",
                            "manual_accel_pct", "manual_brake_pct") and \
                    (isinstance(prm.value, bool) or not isinstance(prm.value, (int, float))):
                return SetParametersResult(successful=False, reason=f"{prm.name} must be a number")
            if prm.name == "control_mode":
                mode = str(prm.value).lower()
                if mode not in MODES:
                    return SetParametersResult(successful=False, reason=f"control_mode must be one of {MODES}")
                if mode != self.mode:
                    self.mode = mode
                    self.zero_commands(f"mode -> {mode}")
                    self.get_logger().info(f"control mode {mode}" + self.describe())
                continue
            if prm.name in ("manual_accel_pct", "manual_brake_pct"):
                if self.mode != "manual":
                    return SetParametersResult(successful=False, reason="not in manual mode (console: mode manual)")
                if not 0.0 <= prm.value <= 100.0:
                    return SetParametersResult(successful=False, reason=f"{prm.name} must be 0..100 %")
                if prm.name == "manual_accel_pct":
                    self.manual_accel_pct = float(prm.value)
                    if prm.value > 0.0:
                        self.manual_brake_pct = 0.0          # one pedal at a time
                else:
                    self.manual_brake_pct = float(prm.value)
                    if prm.value > 0.0:
                        self.manual_accel_pct = 0.0
                cap = self.accel_max_pct if prm.name == "manual_accel_pct" else self.brake_max_pct
                self.get_logger().info(self.describe().strip()
                                       + (f"  (capped to {cap:g} %: raise with amax/bmax)" if prm.value > cap else ""))
                continue
            if prm.name == "i_gain" and prm.value <= 0.0:          # PID() divides by i_gain
                return SetParametersResult(successful=False, reason="i_gain must be > 0")
            if prm.name in ("accel_rate", "accel_down_rate") and not 0.0 < prm.value <= 2.0:
                return SetParametersResult(successful=False, reason=f"{prm.name} must be 0..2 per s")
            if prm.name == "accel_step" and not 0.0 <= prm.value <= 0.2:
                return SetParametersResult(successful=False, reason="accel_step must be 0..0.2 (0 = off)")
            if prm.name == "accel_hold_s" and not 0.0 <= prm.value <= 10.0:
                return SetParametersResult(successful=False, reason="accel_hold_s must be 0..10 s")
            if prm.name == "accel_step":
                self.accel_step = float(prm.value)
            elif prm.name == "accel_hold_s":
                self.accel_hold_s = float(prm.value)
            if prm.name == "accel_rate":
                self.accel_rate = float(prm.value)
            elif prm.name == "accel_down_rate":
                self.accel_down_rate = float(prm.value)
            if prm.name in ("accel_max_pct", "brake_max_pct") and not 0.0 <= prm.value <= 100.0:
                return SetParametersResult(successful=False, reason=f"{prm.name} must be 0..100 %")
            if prm.name == "v_target":
                if not isinstance(prm.value, (int, float)) or not 0.0 <= prm.value < 100.0:
                    return SetParametersResult(successful=False, reason="v_target must be 0..100 mph")
                if self.mode != "pid":
                    return SetParametersResult(successful=False, reason="not in PID mode (console: mode pid)")
                self.set_target_mph(prm.value)
            elif prm.name == "p_gain":
                self.pid.p_gain = float(prm.value)
            elif prm.name == "i_gain":
                self.pid.i_gain = float(prm.value)
            elif prm.name == "accel_max_pct":
                self.accel_max_pct = float(prm.value)
            elif prm.name == "brake_max_pct":
                self.brake_max_pct = float(prm.value)
            elif prm.name in ("dt", "gps_timeout"):
                return SetParametersResult(successful=False, reason=f"{prm.name} is fixed at startup")
        return SetParametersResult(successful=True)

    # ---- control loop ----
    def step(self):
        now = time.monotonic()
        dt = min(max(now - self.t_step, 0.0), 0.1)        # real elapsed time, bounded (timer jitter / stalls)
        self.t_step = now
        gps_ok = self.v_raw is not None and now - self.t_vel < self.gps_timeout
        if not gps_ok:
            if self.gps_ok or self.engaged:
                self.get_logger().warn(f"no GPS velocity for {self.gps_timeout} s -> pedals 0, disengage",
                                       throttle_duration_sec=1.0)
                self.pub_engage.publish(Bool(data=False))
            self.gps_ok = False
            self.pid.reset()
            self.accel_out, self.accel_held, self.accel_pub = 0.0, False, 0.0
            self.publish_pedals(0.0, 0.0)
            return
        self.gps_ok = True

        if self.engaged:
            if self.mode == "manual":
                brake = min(self.manual_brake_pct, self.brake_max_pct) / 100.0
                accel_want = 0.0 if brake > 0.0 else min(self.manual_accel_pct, self.accel_max_pct) / 100.0
                u = accel_want - brake                    # logged on /speed_pid/u like the PID output
                self.pid.reset()                          # PID starts fresh when switched back
            else:
                u = self.pid(self.v_raw, self.v_target, self.accel_max_pct / 100.0, -self.brake_max_pct / 100.0,
                             hold_up=self.accel_held)
                accel_want, brake = pedals(u, self.accel_max_pct, self.brake_max_pct)
            if brake > 0.0:
                accel = 0.0                               # braking: throttle off at once (firmware does too)
            else:
                accel = min(accel_want, self.accel_out + self.accel_rate * dt)        # slow rise
                accel = max(accel, self.accel_out - self.accel_down_rate * dt)    # quicker release
                accel = min(accel, self.accel_max_pct / 100.0)                    # cap lowered live: obey now
            self.accel_held = accel < accel_want - 1e-6 or u > self.accel_max_pct / 100.0
            self.accel_out = accel
            # manual mode: the last step lands exactly on the requested pedal (ap 10 -> 10 %, not 9 %)
            accel = self.step_hold(accel, now, top=accel_want if self.mode == "manual" else None)
        else:
            u, accel, brake = 0.0, 0.0, 0.0               # stay idle until car_serial.py reports relays ON
            self.pid.reset()
            self.accel_out, self.accel_held, self.accel_pub = 0.0, False, 0.0

        self.publish_pedals(accel, brake)
        self.pub_vmph.publish(Float32(data=self.v_raw / MPH_TO_MPS))
        self.pub_u.publish(Float32(data=u))

    def step_hold(self, accel, now, top=None):
        """Rate-limited throttle -> step-and-hold throttle (see accel_step / accel_hold_s).
        top: a level reached exactly instead of rounded down to a step (manual mode setpoint)."""
        if self.accel_step <= 0.0:
            self.accel_pub = accel
            return accel
        cap = self.accel_max_pct / 100.0
        top = cap if top is None else min(top, cap)
        q = top if accel >= top - 1e-6 else math.floor(accel / self.accel_step + 1e-6) * self.accel_step
        q = round(min(q, cap), 3)
        if abs(q - self.accel_pub) < 1e-9:
            return self.accel_pub
        urgent = (q <= 1e-9                                       # full release / braking
                  or self.accel_pub > cap + 1e-9                  # cap lowered live
                  or q <= self.accel_pub - 2 * self.accel_step + 1e-9)   # big drop
        if urgent or now - self.t_pub_up >= self.accel_hold_s:   # otherwise at most one change per hold
            self.accel_pub = q
            self.t_pub_up = now
        return self.accel_pub

    def publish_pedals(self, accel, brake):
        self.pub_accel.publish(Float32(data=accel))
        self.pub_brake.publish(Float32(data=brake))
        self.last_pedals = (accel, brake)

    def write_state(self):
        """Small JSON status for the GUI; written atomically, errors ignored."""
        accel, brake = getattr(self, "last_pedals", (0.0, 0.0))
        st = {"t": time.time(), "pid": os.getpid(), "mode": self.mode, "engaged": self.engaged,
              "gps_ok": self.gps_ok, "target_mph": round(self.v_target / MPH_TO_MPS, 2),
              "speed_mph": None if self.v_raw is None else round(self.v_raw / MPH_TO_MPS, 2),
              "manual_accel_pct": self.manual_accel_pct, "manual_brake_pct": self.manual_brake_pct,
              "accel_max_pct": self.accel_max_pct, "brake_max_pct": self.brake_max_pct,
              "accel_rate": self.accel_rate, "accel_step": self.accel_step, "accel_hold_s": self.accel_hold_s,
              "p_gain": self.pid.p_gain, "i_gain": self.pid.i_gain,
              "accel_out_pct": round(accel * 100, 1), "brake_out_pct": round(brake * 100, 1)}
        try:
            tmp = STATE_FILE + ".tmp"
            with open(tmp, "w") as f:
                json.dump(st, f)
            os.replace(tmp, STATE_FILE)
        except OSError:
            pass


def main():
    rclpy.init()
    node = SpeedPIDNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_pedals(0.0, 0.0)                 # last word: release the throttle
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
