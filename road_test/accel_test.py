#!/usr/bin/env python3
"""Open-loop accelerator test: a fixed throttle profile, no PID.

Checks whether the car's throttle cut-out depends on how FAST the pedal signal
rises (the PID ramped it ~0.25/s up to 0.9). Runs next to car_serial.py --ros
and the Xsens driver. STOP speed_pid.py FIRST (Ctrl-C its pane) -- it also
publishes /dbw/accel_cmd; this script refuses to run while anything else does.

    python3 accel_test.py                       # ramp 0 -> 0.20 over 4 s, hold 6 s
    python3 accel_test.py --level 0.25 --ramp 8 --hold 6
    python3 accel_test.py --level 0.20 --ramp 0 # STEP to 0.20 (compare with a slow ramp)

Profile: engage -> 1 s at 0 -> ramp to --level over --ramp s -> hold --hold s
         -> back to 0 -> disengage.
Aborts (accel 0 + disengage) on: Ctrl-C, ESP32 TRIP / brake-pedal override,
relays dropping, speed above --vmax, lost IMU velocity.
Steering is held at 0 deg (straight) the whole time -- straight road only.

Every sample (20 Hz) goes to accel_test_<time>.csv in this folder.
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

MPS_TO_MPH = 1.0 / 0.44704
HARD_MAX = 0.35            # never command more than this from this script


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--level", type=float, default=0.20, help=f"hold throttle, 0..{HARD_MAX} (default 0.20)")
    ap.add_argument("--ramp", type=float, default=4.0, help="seconds to ramp 0 -> level; 0 = step (default 4)")
    ap.add_argument("--hold", type=float, default=6.0, help="seconds to hold level (default 6)")
    ap.add_argument("--vmax", type=float, default=15.0, help="abort above this speed, mph (default 15)")
    a = ap.parse_args()
    if not 0.0 < a.level <= HARD_MAX:
        ap.error(f"--level must be in (0, {HARD_MAX}]")

    rclpy.init()
    n = Node("dbw_accel_test")
    pub_eng = n.create_publisher(Bool, "/dbw/engage", 10)
    pub_st = n.create_publisher(Float32, "/dbw/steering_cmd", 10)
    pub_acc = n.create_publisher(Float32, "/dbw/accel_cmd", 10)
    pub_brk = n.create_publisher(Float32, "/dbw/brake_cmd", 10)
    S = {"state": "?", "engaged": None, "v": None, "t_v": 0.0, "status": ""}

    def on_vel(m):
        if math.isfinite(m.vector.x) and math.isfinite(m.vector.y):
            S["v"] = math.hypot(m.vector.x, m.vector.y) * MPS_TO_MPH
            S["t_v"] = time.monotonic()

    n.create_subscription(String, "/dbw/state", lambda m: S.__setitem__("state", m.data), 50)
    n.create_subscription(Bool, "/dbw/engaged", lambda m: S.__setitem__("engaged", m.data), 50)
    n.create_subscription(String, "/dbw/status", lambda m: S.__setitem__("status", m.data), 10)
    n.create_subscription(Vector3Stamped, "/filter/velocity", on_vel, 50)

    # --- preflight: discovery, no competing publisher, bridge + IMU alive ---
    t_end = time.monotonic() + 3.0
    while time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    others = [i.node_name for i in n.get_publishers_info_by_topic("/dbw/accel_cmd") if i.node_name != n.get_name()]
    if others:
        print(f"ABORT: other node(s) publish /dbw/accel_cmd: {others}. Ctrl-C speed_pid.py first.")
        return finish(n, pub_eng, None)
    if S["state"] != "SAFE":
        print(f"ABORT: bridge state is '{S['state']}' (want SAFE). Is car_serial.py --ros running and disengaged?")
        return finish(n, pub_eng, None)
    if S["v"] is None:
        print("ABORT: no /filter/velocity. Is the Xsens driver running?")
        return finish(n, pub_eng, None)

    fname = time.strftime("accel_test_%H%M%S.csv")
    f = open(fname, "w")
    f.write("t,phase,cmd_accel,state,relays,speed_meas,esp_status\n")
    print(f"level {a.level:.2f}  ramp {a.ramp:.1f} s  hold {a.hold:.1f} s  vmax {a.vmax:.0f} mph  -> {fname}")
    print("Foot off the brake, hands ready on the wheel. Brake pedal / F12 aborts. Starting in 2 s...")
    t_end = time.monotonic() + 2.0
    while time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)

    # phases: (name, duration, accel(t_in_phase))
    L, R = a.level, a.ramp
    phases = [("settle", 1.0, lambda t: 0.0)]
    if R > 0:
        phases.append(("ramp", R, lambda t: L * t / R))
    phases += [("hold", a.hold, lambda t: L), ("release", 1.5, lambda t: 0.0)]

    t0 = time.monotonic()
    accel = 0.0
    why = "done"
    try:
        for _ in range(3):
            pub_eng.publish(Bool(data=True))
            rclpy.spin_once(n, timeout_sec=0.02)
        # wait for relays (stream zeros meanwhile so the bridge watchdog is fed)
        t_end = time.monotonic() + 2.0
        while S["engaged"] is not True:
            stream(pub_st, pub_acc, pub_brk, 0.0)
            rclpy.spin_once(n, timeout_sec=0.05)
            if time.monotonic() > t_end:
                raise RuntimeError(f"relays did not come on (state {S['state']})")
        nxt = time.monotonic()
        for name, dur, prof in phases:
            tp0 = time.monotonic()
            print(f"{tp0 - t0:6.2f}  >>> {name}")
            while (tp := time.monotonic() - tp0) < dur:
                accel = min(HARD_MAX, max(0.0, prof(tp)))
                if time.monotonic() >= nxt:
                    nxt += 0.05
                    stream(pub_st, pub_acc, pub_brk, accel)
                    t = time.monotonic() - t0
                    v = S["v"] if S["v"] is not None else float("nan")
                    f.write(f"{t:.3f},{name},{accel:.3f},{S['state']},{S['engaged']},{v:.2f},"
                            f"\"{S['status'][:7]}\"\n")
                    if int(t * 20) % 5 == 0:
                        print(f"{t:6.2f}  cmd {accel:.2f}  {S['state']:4s}  {v:5.2f} mph")
                rclpy.spin_once(n, timeout_sec=0.01)
                if S["state"] == "TRIP":
                    raise RuntimeError("ESP32 TRIP / brake-pedal override")
                if S["engaged"] is False:
                    raise RuntimeError("relays dropped (disengaged elsewhere -- F12 / console / watchdog)")
                if S["v"] is not None and S["v"] > a.vmax:
                    raise RuntimeError(f"speed {S['v']:.1f} mph > vmax {a.vmax:.0f}")
                if time.monotonic() - S["t_v"] > 0.5:
                    raise RuntimeError("IMU velocity stale")
    except RuntimeError as e:
        why = f"ABORT: {e}"
    except KeyboardInterrupt:
        why = "ABORT: Ctrl-C"
    print(f"{time.monotonic() - t0:6.2f}  >>> {why}")
    finish(n, pub_eng, (pub_st, pub_acc, pub_brk))
    f.close()
    print(f"log: {fname}")


def stream(pub_st, pub_acc, pub_brk, accel):
    pub_st.publish(Float32(data=0.0))
    pub_acc.publish(Float32(data=accel))
    pub_brk.publish(Float32(data=0.0))


def finish(n, pub_eng, pubs):
    for _ in range(3):
        if pubs:
            stream(*pubs, 0.0)
        pub_eng.publish(Bool(data=False))
        rclpy.spin_once(n, timeout_sec=0.03)
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
