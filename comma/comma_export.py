#!/usr/bin/env python3
"""
Export a comma route into one .zip for analysing lateral control -- built for
studying vehicle turning at intersections.

Streams (all CSVs share seg,log_mono_ns,t_wall_unix so they join on time):

  carstate.csv    ~100 Hz  speed, steering angle/rate/torque, yaw rate,
                            per-wheel speed, gear, standstill
  lateral.csv     ~100 Hz  the control loop: model desired curvature ->
                            controller desired/current curvature ->
                            commanded angle/torque/curvature -> actuator output
                            -> actual angle; lat active/saturated, EPS torque,
                            driver override, engaged/MADS, lateral delay
  imu.csv         ~100 Hz  raw accelerometer + gyroscope (device/IMU frame)
  pose.csv        ~17 Hz   fused liveLocationKalman: velocity, acceleration,
                            angular velocity (device + NED), orientation NED,
                            geodetic position, *_ok flags
  model_path.csv  ~20 Hz   per model frame: desired curvature/accel, planned
                            path lateral offset & heading at 0/5/10/15/20/30 m,
                            planned yaw rate, lane offsets, lane-change &
                            lane-turn state, turn-left/right desire probs
  long_plan.csv   ~20 Hz   speed/accel plan, shouldStop, source
  odometry.csv    ~17 Hz   cameraOdometry velocity + angular rate (vision)
  events.csv       event   onroadEvents / onroadEventsSP, one row per event
                            with its true flags -- catches steerSaturated,
                            turningIndicatorOn, disengagements during turns
  gps.csv         ~10 Hz   raw GPS
  wide_frames.csv  --fps   one row per exported wide-cam image, speed/steer/gps
                            joined in
  images/segNNN/<segId>_fid<frameId>.jpg     wide (ecamera) frames
  images_narrow/...                          road (fcamera) frames, with --narrow
  images_driver/...                          driver-monitoring (dcamera) frames,
                                             with --driver
  meta.json       route/device/branch, measured sample_rates_hz, and a
                  slow_params block: carParams (steerRatio, steerActuatorDelay,
                  lateralTuning...), lateralDelay, lateralTorqueParameters

Works on stock openpilot and forks (sunnypilot etc.) -- only reads upstream
cereal messages and tolerates missing fields. Run --probe on an unfamiliar
build first.

RUN ON THE DEVICE with openpilot's python (bare python3 lacks capnp):

    scp comma_export.py comma:/data/
    ssh comma
    PY="PYTHONPATH=/data/openpilot /usr/local/venv/bin/python"

    eval $PY /data/comma_export.py                  # list routes
    eval $PY /data/comma_export.py --probe          # inspect newest route
    eval $PY /data/comma_export.py <route>          # full export (all CSVs)

    # options:
    #   --minimal        only carstate/gps/wide frames (fast, old behaviour)
    #   --narrow         also export road-camera (fcamera) frames
    #   --segments 3:7   inclusive segment range
    #   --fps 2          wide/road frame sample rate; 0 = every frame
    #   --scale 960      resize frames to this width; 0 = native
    #   --quality 85     jpeg quality
    #   --no-images      every CSV but no frame extraction
    #   --out PATH       output zip

Then from your Mac:
    scp 'comma:/data/media/0/<route>_export.zip' .

Verified on sunnypilot hkg-angle-steering-2025 / AGNOS 19.6 (comma 3X), 2026-09-02.
"""

import argparse
import bisect
import datetime
import glob
import json
import os
import shutil
import sys
import tempfile
import zipfile
from types import SimpleNamespace
import sys as _sys, os as _os
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))

# Some builds (e.g. sunnypilot hkg-angle-steering-2025) ship a read-only venv
# without PyAV. Recovery: `pip install --target /data/pyextra av` once, and this
# picks it up automatically so the run command stays the same.
if os.path.isdir("/data/pyextra") and "/data/pyextra" not in sys.path:
    sys.path.insert(0, "/data/pyextra")

# Device default; override on a PC with e.g. REALDATA=~/op-realdata
REALDATA = os.path.expanduser(os.environ.get("REALDATA", "/data/media/0/realdata"))

# GPS message name varies by build: ublox -> gpsLocationExternal; qcom -> gpsLocation.
GPS_KEYS = ("gpsLocationExternal", "gpsLocation")

# planned path sampled at these forward distances (metres)
PATH_X = (0, 5, 10, 15, 20, 30)


# ----------------------------------------------------------------------------- #
# small helpers
# ----------------------------------------------------------------------------- #
def _g(obj, name, default=""):
    """Attr access tolerant of fork/version differences and unset capnp unions."""
    try:
        return getattr(obj, name)
    except Exception:  # noqa: BLE001
        return default


def _s(v):
    """str() for a capnp value, also for an enum number this schema has no name for
    (log from newer device software): gives "unknown(<n>)" instead of raising."""
    try:
        return str(v)
    except Exception:  # noqa: BLE001  capnp: "Member was null."
        raw = getattr(v, "raw", None)
        return f"unknown({raw})" if raw is not None else ""


def _num(v, default=0.0):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _f(v, p=4):
    try:
        return f"{float(v):.{p}f}"
    except (TypeError, ValueError):
        return ""


def _xyz3(obj):
    """A capnp {x,y,z} XYZMeasurement -> (a,b,c) strings (livePose shape)."""
    if obj is None:
        return ("", "", "")
    try:
        return (_f(obj.x), _f(obj.y), _f(obj.z))
    except Exception:  # noqa: BLE001
        return ("", "", "")


def _list3(obj, name):
    """A capnp {value:[3]} or [3] list -> (a,b,c) strings."""
    v = _g(obj, name, None)
    if v is None:
        return ("", "", "")
    val = _g(v, "value", v)
    try:
        return (_f(val[0]), _f(val[1]), _f(val[2]))
    except Exception:  # noqa: BLE001
        return ("", "", "")


def _interp(xs, ys, x):
    if not xs or not ys:
        return ""
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if xs[i] >= x:
            x0, x1, y0, y1 = xs[i - 1], xs[i], ys[i - 1], ys[i]
            return y0 if x1 == x0 else y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return ys[-1]


def _require_capnp():
    try:
        import capnp  # noqa: F401
    except ImportError:
        op = os.environ.get("OPENPILOT_PREFIX") or "/data/openpilot"
        _die("capnp not importable -- wrong python. Re-run with openpilot's:\n"
             f"    PYTHONPATH={op} /usr/local/venv/bin/python {os.path.basename(__file__)} ...")


def _die(msg):
    print(msg)
    raise SystemExit(1)


def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ""


def _cmd(line):
    import subprocess
    try:
        return subprocess.check_output(line, shell=True, text=True,
                                       stderr=subprocess.DEVNULL).strip()
    except Exception:  # noqa: BLE001
        return ""


def _scalars(obj, keys):
    out = {}
    for k in keys:
        v = _g(obj, k, None)
        if v is None:
            continue
        out[k] = v if isinstance(v, (int, float, bool, str)) else _s(v)
    return out


# ----------------------------------------------------------------------------- #
# route discovery
# ----------------------------------------------------------------------------- #
def _routes():
    routes = {}
    for s in glob.glob(os.path.join(REALDATA, "*--*--*")):
        if not os.path.isdir(s):
            continue
        base = os.path.basename(s)
        try:
            int(base.rsplit("--", 1)[1])
        except ValueError:
            continue
        routes.setdefault(base.rsplit("--", 1)[0], []).append(s)
    return routes


def list_routes():
    routes = _routes()
    if not routes:
        print(f"no routes under {REALDATA}")
        return
    for route in sorted(routes, key=lambda r: max(os.path.getmtime(p) for p in routes[r])):
        segs = routes[route]
        mt = max(os.path.getmtime(p) for p in segs)
        stamp = datetime.datetime.fromtimestamp(mt).strftime("%Y-%m-%d %H:%M")
        wide = any(os.path.exists(os.path.join(s, "ecamera.hevc")) for s in segs)
        print(f"{route:34s} {len(segs):3d} seg  last {stamp}{'' if wide else '  (no ecamera.hevc)'}")


def newest_route():
    routes = _routes()
    return max(routes, key=lambda r: max(os.path.getmtime(p) for p in routes[r])) if routes else None


def segments_for(route, seg_range):
    out = []
    for p in glob.glob(os.path.join(REALDATA, f"{route}--*")):
        try:
            n = int(os.path.basename(p).rsplit("--", 1)[1])
        except ValueError:
            continue
        if seg_range and not (seg_range[0] <= n <= seg_range[1]):
            continue
        out.append((n, p))
    return sorted(out)


def rlog_path(seg_dir):
    for name in ("rlog.zst", "rlog", "rlog.bz2"):
        p = os.path.join(seg_dir, name)
        if os.path.exists(p):
            return p
    return None


# ----------------------------------------------------------------------------- #
# probe
# ----------------------------------------------------------------------------- #
def probe(route):
    _require_capnp()
    from openpilot.tools.lib.logreader import LogReader
    from collections import Counter

    segs = segments_for(route, None)
    if not segs:
        _die(f"no segments for {route}")
    segnum, seg_dir = segs[0]
    rl = rlog_path(seg_dir)
    if not rl:
        _die(f"no rlog in {seg_dir}")

    counts, sample = Counter(), {}
    skipped = 0
    for m in LogReader(rl):
        try:
            w = m.which()
        except Exception:
            # Event union tag not present in this openpilot's cereal schema.
            # Happens when the log came from a newer build or a fork with its
            # own customReserved* messages. Those are not consumed here anyway.
            skipped += 1
            continue
        counts[w] += 1
        sample.setdefault(w, m)
    if skipped:
        print(f"note: skipped {skipped} messages unknown to this cereal schema")

    print(f"route {route}  segment {segnum}\n\nservices logged:")
    for k in sorted(counts):
        print(f"  {counts[k]:7d}  {k}")

    gk = next((k for k in GPS_KEYS if k in sample), None)
    need = ["carState", "carControl", "carOutput", "controlsState", "selfdriveState",
            "modelV2", "longitudinalPlan", "liveLocationKalman", "livePose",
            "lateralDelay", "onroadEvents", "accelerometer", "gyroscope",
            "cameraOdometry", "wideRoadEncodeIdx", "narrowRoadEncodeIdx",
            "roadEncodeIdx", "driverEncodeIdx", "deviceMotion", "cabinEncodeIdx", gk]
    print("\nwhat this script uses:")
    print(f"  GPS message : {gk or 'NONE -- gps columns blank'}")
    for k in need:
        if not k:
            continue
        if k in sample:
            obj = getattr(sample[k], k)
            fs = sorted(f for f in dir(obj) if not f.startswith("_") and f not in
                        ("schema", "to_dict", "which", "as_builder", "copy", "is_root", "total_size"))
            print(f"  {k}: {fs}")
        else:
            print(f"  {k}: ABSENT")


# ----------------------------------------------------------------------------- #
# extraction
# ----------------------------------------------------------------------------- #
CLOCK_MIN_UNIX = 1735689600   # 2025-01-01: earlier system-clock readings are not real time


def clock_offset(pairs):
    """boot->unix offset from the comma's system clock (`clocks` messages), for routes without a GPS fix.

    The comma has no working RTC: after a boot its clock reads 1970 or AGNOS's default (2023-11-21) until
    NTP (or GPS) sets it, often partway through a route. Readings before CLOCK_MIN_UNIX are skipped and the
    offset is the median of the readings after the last jump of more than 1 s (the clock after it was set).
    The boot clock (logMonoTime) does not jump, so the offset fixes the whole route, the start included."""
    offs = [u - mn / 1e9 for mn, u in pairs if u >= CLOCK_MIN_UNIX]
    if not offs:
        return None
    last = 0
    for i in range(1, len(offs)):
        if abs(offs[i] - offs[i - 1]) > 1.0:
            last = i
    d = sorted(offs[last:])
    return d[len(d) // 2]


def apply_wall_clock(S):
    """Fill every row's t_wall_unix from the GPS-derived boot->unix offset (or, with no GPS fix, from the
    comma's system clock: clock_offset). Shared with the live collector so both use the same time base.
    S.wall_source says which one was used."""
    offset, S.wall_source = None, "none"
    if S.gps_pairs:
        d = sorted(u - mn / 1e9 for mn, u in S.gps_pairs)
        offset, S.wall_source = d[len(d) // 2], "gps"
    elif getattr(S, "clock_pairs", None):
        offset = clock_offset(S.clock_pairs)
        if offset is not None:
            S.wall_source = "clocks"

    def wall(ns):
        return "" if offset is None else f"{int(ns) / 1e9 + offset:.3f}"

    for buf in (S.cs_rows, S.gps_rows, S.lat_rows, S.pose_rows, S.model_rows,
                S.lplan_rows, S.odo_rows, S.evt_rows, S.imu_rows):
        for r in buf:
            r[2] = wall(r[1])
    return offset


def join_frames(S, offset):
    """Join the nearest speed / steer angle / GPS fix onto every frame row.
    Shared with the live collector, which captures frames over VisionIPC."""
    def wall(ns):
        return "" if offset is None else f"{int(ns) / 1e9 + offset:.3f}"

    def nearest(ts, ref):
        if not ts:
            return None
        i = bisect.bisect_left(ts, ref)
        if i == 0:
            return 0
        if i >= len(ts):
            return len(ts) - 1
        return i if (ts[i] - ref) < (ref - ts[i - 1]) else i - 1

    for buf in (S.frame_rows, S.nframe_rows, S.dframe_rows):
        for r in buf:
            sof_s = int(r[3]) / 1e9
            ci, gi = nearest(S.cs_t, sof_s), nearest(S.gps_t, sof_s)
            r[6] = wall(int(r[3]))
            r[7] = _f(S.cs_v[ci]) if ci is not None else ""
            r[8] = _f(S.cs_kph[ci]) if ci is not None else ""
            r[9] = _f(S.cs_steer[ci]) if ci is not None else ""
            r[10] = f"{S.gps_lat[gi]:.7f}" if gi is not None else ""
            r[11] = f"{S.gps_lon[gi]:.7f}" if gi is not None else ""


def make_streams(full=True):
    """Row buffers + the per-message consumer, shared by the offline exporter and
    the live collector so the CSV-building logic exists exactly once.
    `consume` is the body of the old LogReader loop, unchanged.
    """
    # row buffers
    cs_rows, gps_rows, frame_rows, nframe_rows = [], [], [], []
    dframe_rows = []
    lat_rows, imu_rows, pose_rows, model_rows, lplan_rows, odo_rows, evt_rows = \
        [], [], [], [], [], [], []
    gps_pairs, gps_key_used, services = [], set(), set()
    clock_pairs = []   # (logMonoTime, unix s) from `clocks`: the comma's system clock, used when no GPS fix
    seen_llk = False   # saw liveLocationKalman*, which outranks livePose

    # nearest-lookup arrays for the frame joins
    cs_t, cs_v, cs_kph, cs_steer = [], [], [], []
    gps_t, gps_lat, gps_lon = [], [], []

    # carried-forward latest values from the slower streams
    cur = {}
    slow = {"carParams": {}, "carParamsSP": {}, "lateralDelay": {},
            "lateralTorqueParameters": {}, "vehicleParameters": {}}
    enc, enc_n, enc_d = {}, {}, {}
    c = {"cs": 0, "lat": 0, "imu": 0, "pose": 0, "model": 0, "evt": 0}

    def consume(m, w, mono, segnum=0):
        """Handle one cereal message. `w` is m.which(), `mono` its logMonoTime."""
        nonlocal seen_llk
        if w == "clocks":
            wt = _g(m.clocks, "wallTimeNanos", 0) or 0
            if wt:
                clock_pairs.append((mono, wt / 1e9))
            return
        if w == "carState":
            cf = m.carState
            v = _num(_g(cf, "vEgo", 0.0))
            ang = _num(_g(cf, "steeringAngleDeg", 0.0))
            ws = _g(cf, "wheelSpeeds", None)
            cs_rows.append([
                segnum, mono, "",
                _f(v), _f(v * 3.6), _f(_g(cf, "vEgoRaw", 0.0)),
                _f(_g(cf, "vEgoCluster", 0.0)), _f(_g(cf, "aEgo", 0.0)),
                _f(ang), _f(_g(cf, "steeringRateDeg", 0.0)),
                _f(_g(cf, "steeringAngleOffsetDeg", 0.0)),
                _f(_g(cf, "steeringTorque", 0.0), 2), _f(_g(cf, "steeringTorqueEps", 0.0), 2),
                _f(_g(cf, "yawRate", 0.0), 5),
                _f(_g(ws, "fl", 0.0)), _f(_g(ws, "fr", 0.0)),
                _f(_g(ws, "rl", 0.0)), _f(_g(ws, "rr", 0.0)),
                int(bool(_g(cf, "steeringPressed", False))),
                int(bool(_g(cf, "standstill", False))),
                _s(_g(cf, "gearShifter", "")),
                _f(_g(cf, "vCruise", _g(cf, "vCruiseCluster", 0.0)), 2),
            ])
            cs_t.append(mono / 1e9)
            cs_v.append(v)
            cs_kph.append(v * 3.6)
            cs_steer.append(ang)
            cur.update(v_ego=v, steer_actual=ang,
                       yaw_rate=_num(_g(cf, "yawRate", 0.0)),
                       eps_torque=_num(_g(cf, "steeringTorqueEps", 0.0)),
                       driver_torque=_num(_g(cf, "steeringTorque", 0.0)),
                       steer_pressed=int(bool(_g(cf, "steeringPressed", False))),
                       standstill=int(bool(_g(cf, "standstill", False))))
            c["cs"] += 1

        elif w in GPS_KEYS:
            gpx = getattr(m, w)
            gps_key_used.add(w)
            ums = _g(gpx, "unixTimestampMillis", 0) or 0
            fix = bool(_g(gpx, "hasFix", False))
            if fix and ums > 0:
                gps_pairs.append((mono, ums / 1000.0))
            la, lo = _num(_g(gpx, "latitude", 0.0)), _num(_g(gpx, "longitude", 0.0))
            gps_rows.append([
                segnum, mono, "", f"{ums / 1000.0:.3f}",
                f"{la:.7f}", f"{lo:.7f}", _f(_g(gpx, "altitude", 0.0), 2),
                _f(_g(gpx, "speed", 0.0)), _f(_g(gpx, "bearingDeg", 0.0), 3),
                _f(_g(gpx, "horizontalAccuracy", 0.0), 2), _f(_g(gpx, "verticalAccuracy", 0.0), 2),
                _g(gpx, "satelliteCount", ""), int(fix),
            ])
            gps_t.append(mono / 1e9)
            gps_lat.append(la)
            gps_lon.append(lo)

        elif w == "wideRoadEncodeIdx":
            e = m.wideRoadEncodeIdx
            if _g(e, "segmentNum", segnum) == segnum:
                enc[e.segmentId] = (e.frameId, e.timestampSof, e.timestampEof)
        elif w in ("narrowRoadEncodeIdx", "roadEncodeIdx"):
            # upstream names the road camera's index roadEncodeIdx; some forks
            # emit narrowRoadEncodeIdx instead. Either fills the narrow buffer.
            e = getattr(m, w)
            if _g(e, "segmentNum", segnum) == segnum:
                enc_n[e.segmentId] = (e.frameId, e.timestampSof, e.timestampEof)
        elif w in ("driverEncodeIdx", "cabinEncodeIdx"):
            # newer openpilot renamed driverEncodeIdx -> cabinEncodeIdx (same ordinal)
            e = getattr(m, w)
            if _g(e, "segmentNum", segnum) == segnum:
                enc_d[e.segmentId] = (e.frameId, e.timestampSof, e.timestampEof)

        if not full:
            return

        # ---- control / model / imu / pose / events ---------------------- #
        if w == "carControl":
            a = _g(m.carControl, "actuators", None)
            cur.update(cmd_angle=_g(a, "steeringAngleDeg", ""),
                       cmd_curv=_g(a, "curvature", ""),
                       cmd_torque=_g(a, "torque", ""),
                       lat_active=int(bool(_g(m.carControl, "latActive", False))),
                       long_active=int(bool(_g(m.carControl, "longActive", False))),
                       cc_enabled=int(bool(_g(m.carControl, "enabled", False))))

        elif w == "carOutput":
            ao = _g(m.carOutput, "actuatorsOutput", None)
            cur.update(out_angle=_g(ao, "steeringAngleDeg", ""),
                       out_torque=_g(ao, "torque", ""),
                       out_torque_can=_g(ao, "torqueOutputCan", ""),
                       out_curv=_g(ao, "curvature", ""))

        elif w == "selfdriveState":
            cur.update(sds_active=int(bool(_g(m.selfdriveState, "active", False))),
                       sds_enabled=int(bool(_g(m.selfdriveState, "enabled", False))),
                       sds_state=_s(_g(m.selfdriveState, "state", "")))
        elif w == "carControlSP":
            mads = _g(m.carControlSP, "mads", None)
            cur["mads_active"] = int(bool(_g(mads, "active", False)))

        elif w == "lateralDelay":
            cur["lat_delay_s"] = _g(m.lateralDelay, "lateralDelay", "")
            slow["lateralDelay"] = _scalars(m.lateralDelay, [
                "lateralDelay", "lateralDelayEstimate", "lateralDelayEstimateStd",
                "calPerc", "validBlocks", "status", "version"])
        elif w == "lateralTorqueParameters":
            slow["lateralTorqueParameters"] = _scalars(m.lateralTorqueParameters, [
                "latAccelFactorFiltered", "latAccelFactorRaw", "frictionCoefficientFiltered",
                "frictionCoefficientRaw", "latAccelOffsetFiltered", "useParams", "valid",
                "calPerc", "version"])
        elif w == "carParams" and not slow["carParams"]:
            slow["carParams"] = _scalars(m.carParams, [
                "carName", "carFingerprint", "brand", "steerRatio", "wheelbase",
                "steerActuatorDelay", "steerLimitTimer", "steerControlType",
                "minSteerSpeed", "tireStiffnessFactor", "mass", "centerToFront",
                "steerAtStandstill", "notCar"])
            lt = _g(m.carParams, "lateralTuning", None)
            if lt is not None:
                slow["carParams"]["lateralTuning"] = _g(lt, "which", lambda: "")() \
                    if callable(_g(lt, "which", None)) else _s(lt)
        elif w == "carParamsSP" and not slow["carParamsSP"]:
            slow["carParamsSP"] = _scalars(m.carParamsSP, [
                "flags", "neuralNetworkLateralControl", "enableMads"])
        elif w == "vehicleParameters" and not slow["vehicleParameters"]:
            slow["vehicleParameters"] = _scalars(m.vehicleParameters, [
                "steerRatio", "steerRatioStd", "steerRatioValid",
                "stiffnessFactor", "stiffnessFactorStd", "stiffnessFactorValid",
                "angleOffsetDeg", "angleOffsetAverageDeg", "angleOffsetValid",
                "angleOffsetAverageValid", "gyroBias", "posenetSpeed",
                "posenetValid", "roll", "sensorValid", "valid"])

        elif w == "controlsState":
            cst = m.controlsState
            ls = _lat_state(cst)
            lat_rows.append([
                segnum, mono, "",
                _f(cur.get("v_ego", "")), _f(cur.get("v_ego", "") and cur["v_ego"] * 3.6),
                _f(cur.get("model_desired_curv", ""), 6),
                _f(_g(cst, "desiredCurvature", ""), 6), _f(_g(cst, "curvature", ""), 6),
                _f(cur.get("cmd_curv", ""), 6), _f(cur.get("cmd_angle", "")),
                _f(cur.get("cmd_torque", ""), 3),
                _f(cur.get("out_angle", "")), _f(cur.get("out_torque", ""), 3),
                _f(cur.get("out_torque_can", ""), 3), _f(cur.get("out_curv", ""), 6),
                _f(cur.get("steer_actual", "")), _f(ls.get("desired_angle", "")),
                ls.get("mode", ""), _bool(ls.get("active", "")),
                _f(ls.get("output", ""), 4), _bool(ls.get("saturated", "")),
                _f(ls.get("error", ""), 4), _f(ls.get("p", ""), 4),
                _f(ls.get("i", ""), 4), _f(ls.get("f", ""), 4),
                _f(cur.get("yaw_rate", ""), 5), _f(cur.get("eps_torque", ""), 2),
                _f(cur.get("driver_torque", ""), 2), cur.get("steer_pressed", ""),
                cur.get("lat_active", ""), cur.get("sds_active", ""),
                cur.get("mads_active", ""), _f(cur.get("lat_delay_s", ""), 3),
            ])
            c["lat"] += 1

        elif w == "accelerometer":
            ax, ay, az = _list3(_g(m.accelerometer, "acceleration", None), "v")
            gx, gy, gz = cur.get("gyro", ("", "", ""))
            imu_rows.append([segnum, _g(m.accelerometer, "timestamp", mono), "",
                             ax, ay, az, gx, gy, gz])
            c["imu"] += 1
        elif w == "gyroscope":
            gv = _g(m.gyroscope, "gyroUncalibrated", None)
            if gv is None:
                gv = _g(m.gyroscope, "gyro", None)
            cur["gyro"] = _list3(gv, "v")

        elif w in ("livePose", "deviceMotion", "liveLocationKalman", "liveLocationKalmanDEPRECATED"):
            # newer openpilot renamed livePose -> deviceMotion (same struct layout)
            # Newer builds and forks log BOTH livePose and
            # liveLocationKalmanDEPRECATED. Prefer the Kalman message: livePose
            # carries no geodetic position and no NED velocity, and stores
            # vectors as {x,y,z} rather than {value:[3]}.
            if w in ("livePose", "deviceMotion"):
                if seen_llk:
                    return
            elif not seen_llk:
                seen_llk = True
                pose_rows.clear()  # drop the few livePose rows seen first
            p = getattr(m, w)
            if w in ("livePose", "deviceMotion"):
                vd = _xyz3(_g(p, "velocityDevice", None))
                ad = _xyz3(_g(p, "accelerationDevice", None))
                wd = _xyz3(_g(p, "angularVelocityDevice", None))
                vn = pg = None
                on = _g(p, "orientationNED", None)
                vnv = pgv = ("", "", "")
                onv = _xyz3(on)
            else:
                vd = _list3(_g(p, "velocityDevice", None), "value")
                ad = _list3(_g(p, "accelerationDevice", None), "value")
                wd = _list3(_g(p, "angularVelocityDevice", None), "value")
                vn = _g(p, "velocityNED", None)
                on = _g(p, "orientationNED", None)
                pg = _g(p, "positionGeodetic", None)
                vnv = _list3(vn, "value")
                onv = _list3(on, "value")
                pgv = _list3(pg, "value")
            pose_rows.append([
                segnum, mono, "",
                vd[0], vd[1], vd[2], ad[0], ad[1], ad[2], wd[0], wd[1], wd[2],
                vnv[0], vnv[1], vnv[2], int(bool(_g(vn, "valid", False))),
                onv[0], onv[1], onv[2], int(bool(_g(on, "valid", False))),
                pgv[0], pgv[1], pgv[2], int(bool(_g(pg, "valid", False))),
                int(bool(_g(p, "gpsOK", _g(p, "gpsValid", False)))),
                int(bool(_g(p, "inputsOK", False))), int(bool(_g(p, "sensorsOK", False))),
                _s(_g(p, "status", "")),
            ])
            c["pose"] += 1

        elif w == "modelDataV2SP":
            cur["lane_turn_dir"] = _s(_g(m.modelDataV2SP, "laneTurnDirection", ""))

        elif w == "modelV2":
            md = m.modelV2
            act = _g(md, "action", None)
            dc = _g(act, "desiredCurvature", "")
            cur["model_desired_curv"] = _num(dc) if dc != "" else cur.get("model_desired_curv", "")
            pos = _g(md, "position", None)
            ori = _g(md, "orientation", None)
            orr = _g(md, "orientationRate", None)
            px = list(_g(pos, "x", []) or [])
            py = list(_g(pos, "y", []) or [])
            oz = list(_g(ori, "z", []) or [])
            y_at = [_f(_interp(px, py, d), 3) for d in PATH_X]
            h_at = [_f(_interp(px, oz, d), 4) for d in PATH_X]
            ll = _g(md, "laneLines", []) or []
            left_y = right_y = ""
            if len(ll) >= 3:
                lx, lly = list(_g(ll[1], "x", []) or []), list(_g(ll[1], "y", []) or [])
                rx, rry = list(_g(ll[2], "x", []) or []), list(_g(ll[2], "y", []) or [])
                left_y, right_y = _f(_interp(lx, lly, 0), 3), _f(_interp(rx, rry, 0), 3)
            meta_ = _g(md, "meta", None)
            ds = list(_g(meta_, "desireState", []) or [])
            model_rows.append([
                segnum, mono, "", _g(md, "frameId", ""),
                _f(dc, 6), _f(_g(act, "desiredAcceleration", ""), 4),
                int(bool(_g(act, "shouldStop", False))),
                _f((oz[0] if oz else ""), 5),
                *y_at, *h_at, left_y, right_y,
                _s(_g(meta_, "laneChangeState", "")), _s(_g(meta_, "laneChangeDirection", "")),
                cur.get("lane_turn_dir", ""),
                _f(ds[1] if len(ds) > 1 else "", 3), _f(ds[2] if len(ds) > 2 else "", 3),
            ])
            c["model"] += 1

        elif w == "longitudinalPlan":
            lp = m.longitudinalPlan
            sp = list(_g(lp, "speeds", []) or [])
            ac = list(_g(lp, "accels", []) or [])
            lplan_rows.append([
                segnum, mono, "", _f(_g(lp, "aTarget", "")),
                int(bool(_g(lp, "shouldStop", False))),
                _s(_g(lp, "longitudinalPlanSource", "")),
                _f(sp[0] if sp else ""), _f(sp[3] if len(sp) > 3 else ""),
                _f(sp[7] if len(sp) > 7 else ""), _f(sp[-1] if sp else ""),
                _f(ac[0] if ac else ""), _f(ac[7] if len(ac) > 7 else ""),
            ])

        elif w == "cameraOdometry":
            co = m.cameraOdometry
            tr = list(_g(co, "trans", []) or [])
            rot = list(_g(co, "rot", []) or [])
            odo_rows.append([
                segnum, mono, "", _g(co, "frameId", ""),
                _f(tr[0] if tr else ""), _f(tr[1] if len(tr) > 1 else ""),
                _f(tr[2] if len(tr) > 2 else ""),
                _f(rot[0] if rot else "", 5), _f(rot[1] if len(rot) > 1 else "", 5),
                _f(rot[2] if len(rot) > 2 else "", 5),
            ])

        elif w in ("onroadEvents", "onroadEventsSP"):
            src = "sp" if w.endswith("SP") else "op"
            for ev in (_g(m, w, []) if w == "onroadEvents" else _g(getattr(m, w), "events", [])) or []:
                flags = [fn for fn in ("enable", "noEntry", "warning", "userDisable",
                                       "softDisable", "immediateDisable", "preEnable",
                                       "permanent", "overrideLateral", "overrideLongitudinal")
                         if bool(_g(ev, fn, False))]
                evt_rows.append([segnum, mono, "", src,
                                 _s(_g(ev, "name", "")), "|".join(flags)])
                c["evt"] += 1

    def new_segment():
        enc.clear(); enc_n.clear(); enc_d.clear()
        for k in c:
            c[k] = 0

    return SimpleNamespace(
        consume=consume, new_segment=new_segment,
        cs_rows=cs_rows, gps_rows=gps_rows, frame_rows=frame_rows, nframe_rows=nframe_rows,
        dframe_rows=dframe_rows,
        lat_rows=lat_rows, imu_rows=imu_rows, pose_rows=pose_rows, model_rows=model_rows,
        lplan_rows=lplan_rows, odo_rows=odo_rows, evt_rows=evt_rows,
        gps_pairs=gps_pairs, gps_key_used=gps_key_used, services=services, clock_pairs=clock_pairs,
        cs_t=cs_t, cs_v=cs_v, cs_kph=cs_kph, cs_steer=cs_steer,
        gps_t=gps_t, gps_lat=gps_lat, gps_lon=gps_lon,
        cur=cur, slow=slow, enc=enc, enc_n=enc_n, enc_d=enc_d, c=c,
    )


def extract(route, args):
    _require_capnp()
    from openpilot.tools.lib.logreader import LogReader

    segs = segments_for(route, args.segments)
    if not segs:
        print(f"no segments for {route}")
        return

    want_images = not args.no_images
    if want_images:
        try:
            import av  # noqa: F401
            from PIL import Image  # noqa: F401
        except ImportError as e:
            print(f"image libs missing ({e}); rerun with --no-images")
            return

    full = not args.minimal
    workdir = tempfile.mkdtemp(prefix="comma_export_")
    img_root = os.path.join(workdir, "images")
    img_root_n = os.path.join(workdir, "images_narrow")
    img_root_d = os.path.join(workdir, "images_driver")

    S = make_streams(full)
    # bind the shared buffers to the names the rest of extract() already uses
    cs_rows, gps_rows, frame_rows, nframe_rows = S.cs_rows, S.gps_rows, S.frame_rows, S.nframe_rows
    dframe_rows = S.dframe_rows
    lat_rows, imu_rows, pose_rows = S.lat_rows, S.imu_rows, S.pose_rows
    model_rows, lplan_rows, odo_rows, evt_rows = S.model_rows, S.lplan_rows, S.odo_rows, S.evt_rows
    gps_pairs, gps_key_used, services = S.gps_pairs, S.gps_key_used, S.services
    cs_t, cs_v, cs_kph, cs_steer = S.cs_t, S.cs_v, S.cs_kph, S.cs_steer
    gps_t, gps_lat, gps_lon = S.gps_t, S.gps_lat, S.gps_lon
    cur, slow = S.cur, S.slow

    dongle_id = ""      # from initData; build_20hz.py uses it to name its output
    for segnum, seg_dir in segs:
        rl = rlog_path(seg_dir)
        if not rl:
            print(f"  seg {segnum:3d}: no rlog, skipped")
            continue
        S.new_segment()
        enc, enc_n, enc_d, c = S.enc, S.enc_n, S.enc_d, S.c

        for m in LogReader(rl):
            try:
                w = m.which()
            except Exception:
                # unknown union tag (newer build / fork custom message) - skip
                continue
            services.add(w)
            mono = m.logMonoTime
            if w == "initData" and not dongle_id:
                dongle_id = _s(_g(m.initData, "dongleId", "") or "")

            S.consume(m, w, mono, segnum)

        nkw = _dump_frames(seg_dir, "ecamera.hevc", segnum, enc, args, img_root, frame_rows) \
            if want_images and enc else 0
        nkn = _dump_frames(seg_dir, "fcamera.hevc", segnum, enc_n, args, img_root_n, nframe_rows) \
            if want_images and args.narrow and enc_n else 0
        nkd = _dump_frames(seg_dir, "dcamera.hevc", segnum, enc_d, args, img_root_d, dframe_rows) \
            if want_images and args.driver and enc_d else 0
        print(f"  seg {segnum:3d}: carState={c['cs']} lateral={c['lat']} imu={c['imu']} "
              f"model={c['model']} pose={c['pose']} events={c['evt']} "
              f"wide_frames={nkw}" + (f" narrow={nkn}" if args.narrow else "")
              + (f" driver={nkd}" if args.driver else ""))

    if not cs_rows and not frame_rows:
        print("nothing extracted")
        shutil.rmtree(workdir, ignore_errors=True)
        return

    # ---- wall clock: unix = boot + offset (median over GPS fixes) ------------ #
    offset = apply_wall_clock(S)

    join_frames(S, offset)

    _write_csvs(workdir, full, cs_rows, gps_rows, frame_rows, nframe_rows, dframe_rows,
                lat_rows, imu_rows, pose_rows, model_rows, lplan_rows, odo_rows, evt_rows)

    # ---- meta ------------------------------------------------------------- #
    def span(ts):
        return (ts[-1] - ts[0]) if len(ts) >= 2 else 0.0

    def rate(n, sp):
        return round(n / sp, 1) if sp > 0 else None

    cs_sp, gps_sp = span(cs_t), span(gps_t)
    fr_t = sorted(int(r[3]) / 1e9 for r in frame_rows)
    rates = {
        "carstate_csv": rate(len(cs_rows), cs_sp),
        "gps_csv": rate(len(gps_rows), gps_sp),
        "wide_frames": rate(len(frame_rows), span(fr_t)),
        "wide_frames_requested": ("all" if args.fps <= 0 else args.fps),
    }
    if full:
        rates.update(
            lateral_csv=rate(len(lat_rows), cs_sp),
            imu_csv=rate(len(imu_rows), span([int(r[1]) / 1e9 for r in imu_rows])),
            pose_csv=rate(len(pose_rows), cs_sp),
            model_path_csv=rate(len(model_rows), cs_sp),
        )
    rates["_note"] = ("carstate/lateral/imu ~100 Hz, pose/model/long_plan/odometry "
                      "~15-20 Hz, gps ~10 Hz -- all full logged rate; "
                      "wide/narrow frames downsampled to --fps.")

    meta = {
        "route": route,
        "dongle_id": dongle_id,
        "segments": [n for n, _ in segs],
        "generated": datetime.datetime.now().isoformat(timespec="seconds"),
        "device_hostname": os.uname().nodename,
        "software_version": _read("/data/openpilot/common/version.h"),
        "git_branch": _cmd("git -C /data/openpilot rev-parse --abbrev-ref HEAD"),
        "git_remote": _cmd("git -C /data/openpilot config --get remote.origin.url"),
        "agnos_version": os.environ.get("AGNOS_VERSION", ""),
        "mode": "minimal" if args.minimal else "full",
        "gps_message_used": sorted(gps_key_used) or ["none"],
        "wall_clock": (f"unix = boot_seconds + {offset:.3f} (median of {len(gps_pairs)} GPS fixes)"
                       if S.wall_source == "gps" else
                       f"unix = boot_seconds + {offset:.3f} (no GPS fix: from the comma system clock, "
                       "clocks messages, after it was set; check it against the other data)"
                       if S.wall_source == "clocks" else "no GPS fix and no valid system clock; t_wall_unix blank"),
        "logged_seconds": round(max(cs_sp, gps_sp, span(fr_t)), 1),
        "sample_rates_hz": rates,
        "counts": {"carState": len(cs_rows), "gps": len(gps_rows), "lateral": len(lat_rows),
                   "imu": len(imu_rows), "pose": len(pose_rows), "model_path": len(model_rows),
                   "events": len(evt_rows), "wide_frames": len(frame_rows),
                   "narrow_frames": len(nframe_rows),
                   "driver_frames": len(dframe_rows)},
        "slow_params": {k: v for k, v in slow.items() if v},
        "services_seen": sorted(services),
        "options": {"fps": args.fps, "scale": args.scale, "quality": args.quality,
                    "images": want_images, "narrow": args.narrow},
        "frames": {
            "boot_clock": "timestamp_sof_ns/_eof_ns share the log_mono_ns clock; "
                          "add wall_clock offset for unix",
            "naming": "images/segNNN/<segId>_fid<frameId>.jpg -- segId = frame index "
                      "in that segment's hevc, from wideRoadEncodeIdx",
        },
        "frames_note": ("device/IMU axes are the comma device frame; see openpilot "
                        "common/transformations for exact conventions. "
                        "path_y_* are planned lateral offset (m, +right) at that "
                        "forward distance; path_heading_* are planned heading (rad)."),
    }
    with open(os.path.join(workdir, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2)

    # Default next to the route store: dirname("/data/media/0/realdata") is
    # "/data/media/0", the original device location, so device behaviour is
    # unchanged; with REALDATA overridden on a PC it lands beside that data.
    # EXPORT_DIR overrides it explicitly; --out still wins over both.
    _outdir = os.environ.get("EXPORT_DIR") or os.path.dirname(REALDATA.rstrip("/")) or "."
    out_zip = args.out or os.path.join(os.path.expanduser(_outdir), f"{route}_export.zip")
    os.makedirs(os.path.dirname(os.path.abspath(out_zip)), exist_ok=True)
    _zip_dir(workdir, out_zip)
    shutil.rmtree(workdir, ignore_errors=True)

    sz = os.path.getsize(out_zip) / 1e6
    print(f"\nwrote {out_zip}  ({sz:.1f} MB)  ~{meta['logged_seconds']} s logged  [{meta['mode']}]")
    print(f"  carstate.csv : {len(cs_rows):6d}  ~{rates['carstate_csv']} Hz")
    if full:
        print(f"  lateral.csv  : {len(lat_rows):6d}  ~{rates.get('lateral_csv')} Hz")
        print(f"  imu.csv      : {len(imu_rows):6d}  ~{rates.get('imu_csv')} Hz")
        print(f"  pose.csv     : {len(pose_rows):6d}  ~{rates.get('pose_csv')} Hz")
        print(f"  model_path   : {len(model_rows):6d}  ~{rates.get('model_path_csv')} Hz")
        print(f"  events.csv   : {len(evt_rows):6d}")
    print(f"  gps.csv      : {len(gps_rows):6d}  ~{rates['gps_csv']} Hz "
          f"(via {', '.join(sorted(gps_key_used)) or 'n/a'})")
    print(f"  wide frames  : {len(frame_rows):6d}  ~{rates['wide_frames']} Hz")
    if args.narrow:
        print(f"  narrow frames: {len(nframe_rows):6d}")
    if S.wall_source == "clocks":
        print("  NOTE: no GPS fix in this route -- lat/lon blank; t_wall_unix from the comma system clock")
    elif offset is None:
        print("  NOTE: no GPS fix in this route -- lat/lon blank, t_wall_unix blank")
    if os.path.exists("/data/media/0"):
        print(f"\nfrom your Mac:  scp 'comma:{out_zip}' .")


def _bool(v):
    return "" if v == "" or v is None else int(bool(v))


def _lat_state(cst):
    """Return the populated lateral sub-controller state, whichever union member."""
    lcs = _g(cst, "lateralControlState", None)
    if lcs is None:
        return {}
    for name in ("angleState", "torqueState", "pidState", "curvatureState"):
        try:
            st = getattr(lcs, name)
            _ = _g(st, "active", None)
        except Exception:  # noqa: BLE001
            continue
        return {"mode": name.replace("State", ""),
                "active": _g(st, "active", ""), "output": _g(st, "output", ""),
                "saturated": _g(st, "saturated", ""),
                "desired_angle": _g(st, "steeringAngleDesiredDeg", ""),
                "error": _g(st, "error", ""), "p": _g(st, "p", ""),
                "i": _g(st, "i", ""), "f": _g(st, "f", "")}
    return {}


def _dump_frames(seg_dir, hevc_name, segnum, enc, args, img_root, rows):
    import av
    from PIL import Image

    hevc = os.path.join(seg_dir, hevc_name)
    if not os.path.exists(hevc):
        return 0
    out_dir = os.path.join(img_root, f"seg{segnum:03d}")
    os.makedirs(out_dir, exist_ok=True)
    # Sample by bucketing on the target period, NOT a greedy minimum gap. The
    # greedy rule silently halves non-divisor rates: with a 20 fps source and
    # --fps 15 (66.7 ms), every second frame arrives 50 ms after the last kept
    # one and is dropped, yielding 10 fps. Bucketing gives a true 15 fps.
    last, kept = None, 0
    rel = os.path.basename(img_root)

    container = av.open(hevc)
    for i, frame in enumerate(container.decode(video=0)):
        meta = enc.get(i)
        if meta is None:
            continue
        fid, sof, eof = meta
        sof_s = sof / 1e9
        if args.fps > 0:
            bucket = int(sof_s * args.fps)
            if bucket == last:
                continue
            last = bucket
        img = frame.to_image()
        if args.scale and img.width > args.scale:
            img = img.resize((args.scale, round(img.height * args.scale / img.width)),
                             Image.BILINEAR)
        name = f"{i:05d}_fid{fid}.jpg"
        img.save(os.path.join(out_dir, name), "JPEG", quality=args.quality, optimize=True)
        rows.append([segnum, fid, i, sof, eof, "", "", "", "", "", "", "",
                     f"{rel}/seg{segnum:03d}/{name}"])
        kept += 1
    container.close()
    return kept


def _write_csvs(wd, full, cs, gps, fr, nfr, dfr, lat, imu, pose, model, lplan, odo, evt):
    import csv

    def w(name, header, rows):
        with open(os.path.join(wd, name), "w", newline="") as fh:
            cw = csv.writer(fh)
            cw.writerow(header)
            cw.writerows(rows)

    w("carstate.csv", [
        "seg", "log_mono_ns", "t_wall_unix", "v_ego_mps", "v_ego_kph", "v_ego_raw_mps",
        "v_ego_cluster_mps", "a_ego_mps2", "steer_angle_deg", "steer_rate_degs",
        "steer_angle_offset_deg", "steer_torque_driver", "steer_torque_eps", "yaw_rate",
        "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "steer_pressed", "standstill",
        "gear", "v_cruise_kph"], cs)

    gps_header = [
        "seg", "log_mono_ns", "t_wall_unix", "gps_unix_s", "lat", "lon", "alt_m",
        "speed_mps", "bearing_deg", "h_acc_m", "v_acc_m", "sat_count", "has_fix"]
    w("gps.csv", gps_header, gps)

    fh = ["seg", "frame_id", "segment_id", "timestamp_sof_ns", "timestamp_eof_ns",
          "t_wall_unix", "v_ego_mps", "v_ego_kph", "steer_angle_deg", "lat", "lon", "image"]
    w("wide_frames.csv", fh, [r[:5] + r[6:] for r in fr])
    if nfr:
        w("narrow_frames.csv", fh, [r[:5] + r[6:] for r in nfr])
    if dfr:
        w("driver_frames.csv", fh, [r[:5] + r[6:] for r in dfr])

    if not full:
        return

    w("lateral.csv", [
        "seg", "log_mono_ns", "t_wall_unix", "v_ego_mps", "v_ego_kph",
        "model_desired_curv", "desired_curv", "current_curv",
        "cmd_curv", "cmd_steer_angle_deg", "cmd_torque",
        "out_steer_angle_deg", "out_torque", "out_torque_can", "out_curv",
        "actual_steer_angle_deg", "ctrl_desired_angle_deg", "lat_mode",
        "lat_ctrl_active", "lat_output", "lat_saturated", "lat_error",
        "lat_p", "lat_i", "lat_f", "yaw_rate", "steer_torque_eps",
        "steer_torque_driver", "steer_pressed", "lat_active", "engaged",
        "mads_active", "lateral_delay_s"], lat)

    w("imu.csv", [
        "seg", "sensor_ts_ns", "t_wall_unix", "accel_x", "accel_y", "accel_z",
        "gyro_x", "gyro_y", "gyro_z"], imu)

    pose_header = [
        "seg", "log_mono_ns", "t_wall_unix",
        "vel_dev_x", "vel_dev_y", "vel_dev_z",
        "accel_dev_x", "accel_dev_y", "accel_dev_z",
        "angvel_dev_x", "angvel_dev_y", "angvel_dev_z",
        "vel_ned_n", "vel_ned_e", "vel_ned_d", "vel_ned_valid",
        "orient_ned_roll", "orient_ned_pitch", "orient_ned_yaw", "orient_ned_valid",
        "pos_lat", "pos_lon", "pos_alt", "pos_valid",
        "gps_ok", "inputs_ok", "sensors_ok", "status"]
    w("pose.csv", pose_header, pose)

    # gps_20hz.csv: position reconstructed at pose rate by dead-reckoning the 20 Hz
    # NED velocity between the 1 Hz GPS fixes, with the closing error redistributed
    # over each interval. See densify_gps.py. Written by both the offline exporter
    # and the live collector, since both go through _write_csvs().
    try:
        from densify_gps import densify_rows, GPS20_HEADER
        dense = densify_rows(pose_header, pose, gps_header, gps)
        if dense:
            w("gps_20hz.csv", GPS20_HEADER, [[r[k] for k in GPS20_HEADER] for r in dense])
    except Exception as e:  # noqa: BLE001 - never lose an export to the optional extra
        print(f"  note: gps_20hz.csv skipped ({type(e).__name__}: {e})")

    w("model_path.csv", ["seg", "log_mono_ns", "t_wall_unix", "frame_id",
        "desired_curv", "desired_accel", "should_stop", "planned_yaw_rate"]
        + [f"path_y_{d}m" for d in PATH_X] + [f"path_heading_{d}m" for d in PATH_X]
        + ["left_lane_y", "right_lane_y", "lane_change_state", "lane_change_dir",
           "lane_turn_dir", "desire_turn_left", "desire_turn_right"], model)

    w("long_plan.csv", [
        "seg", "log_mono_ns", "t_wall_unix", "a_target", "should_stop", "source",
        "speed_now", "speed_~1s", "speed_~2s", "speed_end", "accel_now", "accel_~2s"], lplan)

    w("odometry.csv", [
        "seg", "log_mono_ns", "t_wall_unix", "frame_id",
        "vel_x", "vel_y", "vel_z", "roll_rate", "pitch_rate", "yaw_rate"], odo)

    w("events.csv", [
        "seg", "log_mono_ns", "t_wall_unix", "source", "event", "flags"], evt)


def _zip_dir(src, dst):
    tmp = dst + ".part"
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for root, _, files in os.walk(src):
            for fn in files:
                full = os.path.join(root, fn)
                z.write(full, os.path.relpath(full, src))
    os.replace(tmp, dst)


# ----------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("route", nargs="?")
    ap.add_argument("--segments")
    ap.add_argument("--fps", type=float, default=2.0)
    ap.add_argument("--scale", type=int, default=0)
    ap.add_argument("--quality", type=int, default=85)
    ap.add_argument("--minimal", action="store_true",
                    help="only carstate/gps/wide frames")
    ap.add_argument("--narrow", action="store_true",
                    help="also export road-camera (fcamera) frames")
    ap.add_argument("--driver", action="store_true",
                    help="also export driver-monitoring (dcamera) frames")
    ap.add_argument("--no-images", action="store_true")
    ap.add_argument("--probe", action="store_true")
    ap.add_argument("--out")
    a = ap.parse_args()

    if a.probe:
        r = a.route or newest_route()
        if not r:
            _die("no routes found")
        probe(r)
        return
    if not a.route:
        list_routes()
        return
    if a.segments:
        try:
            lo, hi = a.segments.split(":")
            a.segments = (int(lo), int(hi))
        except ValueError:
            ap.error("--segments must look like 3:7")
    else:
        a.segments = None
    extract(a.route, a)


if __name__ == "__main__":
    main()
