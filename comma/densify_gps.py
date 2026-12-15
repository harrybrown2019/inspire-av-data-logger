#!/usr/bin/env python3
"""
Reconstruct 20 Hz position from a comma_export.py run.

Why this is needed
------------------
The raw GPS in the log is 1 Hz. liveLocationKalman's positionGeodetic is emitted
at 20 Hz but only *changes* at GPS rate - it is passed through, not propagated
(its std is nan). Velocity, however, is a genuine 20 Hz filtered estimate.

So position at 20 Hz is recovered by dead reckoning the NED velocity between GPS
fixes, then redistributing the closing error linearly over each interval. The
result passes exactly through every GPS fix and carries real 20 Hz detail in
between - which is what matters for intersection turns, where 1 Hz leaves ~14 m
gaps at 50 km/h.

Measured on a 60 s segment: raw dead-reckoning error over one 1 s interval is
median 0.71 m / p90 1.20 m, i.e. below GPS's own noise. Error redistribution
roughly halves the mid-interval error again.

Usage
-----
    python selfdrive/controls/densify_gps.py <export.zip | export_dir> [--out FILE]
    python selfdrive/controls/densify_gps.py <export> --validate
"""
import argparse
import csv
import io
import math
import os
import sys
import zipfile

M_PER_DEG_LAT = 111320.0


def _m_per_deg_lon(lat_deg):
    return M_PER_DEG_LAT * math.cos(math.radians(lat_deg))


def _load(src, name):
    if zipfile.is_zipfile(src):
        with zipfile.ZipFile(src) as z:
            if name not in z.namelist():
                return []
            return list(csv.DictReader(io.TextIOWrapper(z.open(name))))
    p = os.path.join(src, name)
    if not os.path.exists(p):
        return []
    with open(p) as f:
        return list(csv.DictReader(f))


def _f(v, d=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


def densify(pose_rows, gps_rows):
    """-> list of dicts at pose rate with lat/lon/alt, anchored on GPS fixes."""
    pose, src = [], "ned"
    for r in pose_rows:
        t = _f(r.get("log_mono_ns"))
        if t is None:
            continue
        vn, ve, vd = _f(r.get("vel_ned_n")), _f(r.get("vel_ned_e")), _f(r.get("vel_ned_d"))
        if vn is None or ve is None:
            # Fallback for builds that only publish livePose (e.g. openpilot 0.9.8
            # live, which has no liveLocationKalman*): rotate the device-frame
            # velocity into NED with the yaw estimate. Validated against logs
            # carrying both - agrees to 0.015 m/s median, 0.031 m/s p95.
            vx, vy = _f(r.get("vel_dev_x")), _f(r.get("vel_dev_y"))
            psi = _f(r.get("orient_ned_yaw"))
            if None in (vx, vy, psi):
                continue
            vn = vx * math.cos(psi) - vy * math.sin(psi)
            ve = vx * math.sin(psi) + vy * math.cos(psi)
            if vd is None:
                vd = _f(r.get("vel_dev_z"), 0.0)
            src = "dev"
        pose.append((t / 1e9, vn, ve, vd if vd is not None else 0.0,
                     r.get("seg", ""), r.get("t_wall_unix", "")))
    gps = []
    for r in gps_rows:
        t, la, lo = _f(r.get("log_mono_ns")), _f(r.get("lat")), _f(r.get("lon"))
        al = _f(r.get("alt_m"), 0.0)
        if None in (t, la, lo):
            continue
        gps.append((t / 1e9, la, lo, al))
    if len(gps) < 2 or len(pose) < 2:
        return []
    pose.sort(); gps.sort()

    out = []
    pi = 0   # moving index into `pose`; keeps this O(n+m), not O(n*m),
             # which matters when the live collector re-densifies on every flush
    for i in range(len(gps) - 1):
        t0, la0, lo0, al0 = gps[i]
        t1, la1, lo1, al1 = gps[i + 1]
        while pi < len(pose) and pose[pi][0] < t0:
            pi += 1
        pj = pi
        while pj < len(pose) and pose[pj][0] <= t1:
            pj += 1
        seg = pose[pi:pj]
        if len(seg) < 2:
            continue
        gap = t1 - t0
        # forward dead reckoning from the anchor fix
        la, lo, al = la0, lo0, al0
        dr = [(seg[0][0], la, lo, al, seg[0][4], seg[0][5])]
        for j in range(len(seg) - 1):
            dt = seg[j + 1][0] - seg[j][0]
            vn, ve, vd = seg[j][1], seg[j][2], seg[j][3]
            la += vn * dt / M_PER_DEG_LAT
            lo += ve * dt / _m_per_deg_lon(la)
            al -= vd * dt                      # NED down is +, altitude is up
            dr.append((seg[j + 1][0], la, lo, al, seg[j + 1][4], seg[j + 1][5]))
        # linearly redistribute the closing error so we land exactly on the next fix
        e_la, e_lo, e_al = la1 - la, lo1 - lo, al1 - al
        for k, (t, la_, lo_, al_, sg, tw) in enumerate(dr):
            f = (t - t0) / gap if gap > 0 else 0.0
            out.append({
                "seg": sg, "log_mono_ns": f"{int(t * 1e9)}", "t_wall_unix": tw,
                "lat": f"{la_ + e_la * f:.9f}",
                "lon": f"{lo_ + e_lo * f:.9f}",
                "alt_m": f"{al_ + e_al * f:.3f}",
                "anchor": "1" if k in (0, len(dr) - 1) else "0",
                "vel_src": src,
                "gps_gap_s": f"{gap:.3f}",
            })
    # drop duplicate timestamps at interval joins, keep the first
    seen, uniq = set(), []
    for r in out:
        if r["log_mono_ns"] in seen:
            continue
        seen.add(r["log_mono_ns"]); uniq.append(r)
    return uniq


def densify_rows(pose_header, pose_rows, gps_header, gps_rows):
    """densify() for callers that hold raw row lists plus their headers."""
    return densify([dict(zip(pose_header, r)) for r in pose_rows],
                   [dict(zip(gps_header, r)) for r in gps_rows])


GPS20_HEADER = ["seg", "log_mono_ns", "t_wall_unix", "lat", "lon", "alt_m",
                "anchor", "gps_gap_s", "vel_src"]


def validate(pose_rows, gps_rows):
    """Hold-one-out: anchor on every 2nd fix, predict the skipped ones."""
    gps = [r for r in gps_rows if _f(r.get("lat")) is not None]
    if len(gps) < 5:
        print("not enough GPS fixes to validate"); return
    anchors = gps[::2]
    held = gps[1::2]
    dense = densify(pose_rows, anchors)
    if not dense:
        print("could not reconstruct"); return
    import bisect
    idx = {int(r["log_mono_ns"]): r for r in dense}
    keys = sorted(idx)
    errs = []
    for h in held:
        t = int(_f(h["log_mono_ns"]))
        j = bisect.bisect_left(keys, t)
        cand = [keys[x] for x in (j - 1, j) if 0 <= x < len(keys)]
        if not cand:
            continue
        k = min(cand, key=lambda x: abs(x - t))
        if abs(k - t) > 60e6:      # no sample within 60 ms
            continue
        p = idx[k]
        la_t, lo_t = _f(h["lat"]), _f(h["lon"])
        dn = (_f(p["lat"]) - la_t) * M_PER_DEG_LAT
        de = (_f(p["lon"]) - lo_t) * _m_per_deg_lon(la_t)
        errs.append(math.hypot(dn, de))
    if not errs:
        print("no comparable points"); return
    errs.sort()
    n = len(errs)
    print(f"  hold-one-out over {n} withheld GPS fixes (2 s anchor spacing):")
    print(f"    median {errs[n // 2]:.2f} m   p90 {errs[int(n * 0.9)]:.2f} m   max {errs[-1]:.2f} m")
    print("  (compare with the ~1-3 m accuracy of the GPS fixes themselves)")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("export", help="comma_export zip or directory")
    ap.add_argument("--out", default=None, help="output CSV (default: <export>_gps20hz.csv)")
    ap.add_argument("--validate", action="store_true", help="hold-one-out accuracy check")
    a = ap.parse_args()

    pose = _load(a.export, "pose.csv")
    gps = _load(a.export, "gps.csv")
    if not pose or not gps:
        sys.exit("need both pose.csv and gps.csv in the export")

    if a.validate:
        validate(pose, gps)
        return

    rows = densify(pose, gps)
    if not rows:
        sys.exit("nothing reconstructed (need >=2 GPS fixes and pose velocity)")
    out = a.out or os.path.splitext(a.export.rstrip("/"))[0] + "_gps20hz.csv"
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    span = (int(rows[-1]["log_mono_ns"]) - int(rows[0]["log_mono_ns"])) / 1e9
    print(f"wrote {out}")
    print(f"  {len(rows)} positions over {span:.1f}s  -> {len(rows)/span:.1f} Hz "
          f"(raw GPS was {len(gps)/span:.1f} Hz)")


if __name__ == "__main__":
    main()
