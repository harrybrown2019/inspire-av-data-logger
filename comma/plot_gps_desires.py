#!/usr/bin/env python3
"""Quality plots for a GPS desires CSV made by make_gps_desires.py.

Adapted from the plot code in ~/Downloads/comma_data_acquisition: the overview map of
extract_turns.py and the per-turn / comparison figures of plot_turns.py (same local east/north
projection and entry-heading rotation). Two PNGs next to the CSV:

  <csv>_overview.png  the whole drive: the map with each turn's GPS window coloured by the
                      signal written (blue = left, orange = right) and a 5 m circle (the comma's
                      trigger radius) at each turn centre; and, against time, the yaw rate with the
                      detection threshold, the steering angle and the speed, with the windows shaded.
                      A good result: every real turn is shaded, nothing else is, and the colour
                      matches the steering angle (+ = left, - = right).
  <csv>_turns.png     one row per turn (as plot_turns.py): the track coloured by speed with the
                      entry / centre / exit, and speed, yaw rate and steering against time from the
                      turn centre; plus a last row comparing all turns, rotated to a common entry
                      heading. A good result: the window starts before the wheel turns and ends
                      after it straightens.

Called by make_gps_desires.py --plot (the GUI's Create route does that).
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt     # noqa: E402
import numpy as np                  # noqa: E402

R_EARTH = 6378137.0
SIG_COLOR = {1: "tab:blue", 2: "tab:orange"}
SIG_NAME = {1: "left", 2: "right"}
TRIGGER_RADIUS_M = 5.0


def to_local_xy(lat, lon, lat0, lon0):
    """Geodetic -> local east/north metres (equirectangular; exact enough per drive)."""
    east = np.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0))
    north = np.radians(lat - lat0) * R_EARTH
    return east, north


def entry_rotated(x, y, t_rel, entry_window=2.0):
    """Rotate the track so the heading just before the turn points along +x (plot_turns.py)."""
    pre = t_rel <= (t_rel.min() + entry_window)
    if pre.sum() < 2:
        pre = np.arange(len(x)) < max(2, len(x) // 10)
    dx = x[pre][-1] - x[pre][0]
    dy = y[pre][-1] - y[pre][0]
    th = math.atan2(dy, dx)
    c, s = math.cos(-th), math.sin(-th)
    return x * c - y * s, x * s + y * c


def col(rows, key):
    return np.array([np.nan if r.get(key) is None else r[key] for r in rows], dtype=float)


def plot(rows, turns, windows, out_csv, rate_thresh, title="", dpi=110):
    """rows: list of dicts t, lat, lon, yaw, steer, v; turns: find_turns() output;
    windows: [(t_start, t_end, signal)] actually written. -> [png paths]"""
    base = os.path.splitext(out_csv)[0]
    t = col(rows, "t")
    t0 = t[0]
    tr = t - t0
    lat, lon = col(rows, "lat"), col(rows, "lon")
    yaw, steer, v = col(rows, "yaw"), col(rows, "steer"), col(rows, "v")
    gps = ~np.isnan(lat) & ~np.isnan(lon)
    ref = np.flatnonzero(gps)[0]
    x, y = to_local_xy(lat, lon, lat[ref], lon[ref])
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.05
    n = max(1, int(round(0.5 / dt)))
    yaw_s = np.convolve(np.nan_to_num(yaw), np.ones(n) / n, mode="same") if n > 1 else np.nan_to_num(yaw)

    def in_window(a, b):
        return (t >= a) & (t <= b) & gps

    # ---------------- overview ---------------- #
    fig = plt.figure(figsize=(16, 9))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.05, 1.4])
    am = fig.add_subplot(gs[:, 0])
    am.plot(x[gps], y[gps], lw=1.2, color="0.75", zorder=1, label="drive")
    for k, (a, b, sig) in enumerate(windows):
        m = in_window(a, b)
        if m.any():
            am.plot(x[m], y[m], lw=4, color=SIG_COLOR[sig], zorder=3, solid_capstyle="round")
    for k, tn in enumerate(turns):
        i = int(np.argmin(np.abs(t - tn["t_centre"])))
        if gps[i]:
            am.add_patch(plt.Circle((x[i], y[i]), TRIGGER_RADIUS_M, fill=False, ls="--", lw=1,
                                    color=SIG_COLOR[tn["signal"]], zorder=4))
            am.annotate(f"T{k + 1} {SIG_NAME[tn['signal']]}", (x[i], y[i]), xytext=(8, 8),
                        textcoords="offset points", fontsize=11, fontweight="bold",
                        color=SIG_COLOR[tn["signal"]], zorder=5)
    am.plot(x[ref], y[ref], "^", ms=11, color="tab:green", zorder=5, label="start")
    for sig in (1, 2):
        am.plot([], [], lw=4, color=SIG_COLOR[sig], label=f"signal {sig} = turn {SIG_NAME[sig]}")
    am.plot([], [], ls="--", color="0.4", label=f"{TRIGGER_RADIUS_M:g} m trigger radius")
    am.set_aspect("equal", adjustable="datalim")
    am.set_xlabel("east (m)")
    am.set_ylabel("north (m)")
    am.grid(alpha=0.3)
    am.legend(fontsize=9, loc="best")
    am.set_title("map")

    series = ((yaw_s, "yaw rate (rad/s, smoothed)\n+ = right", "tab:red"),
              (steer, "steering angle (deg)\n+ = left", "tab:purple"),
              (v * 2.23694, "speed (mph)", "tab:blue"))
    axs = []
    for r, (data, label, c) in enumerate(series):
        ax = fig.add_subplot(gs[r, 1], sharex=axs[0] if axs else None)
        ax.plot(tr, data, color=c, lw=1.1)
        for a, b, sig in windows:
            ax.axvspan(a - t0, b - t0, color=SIG_COLOR[sig], alpha=0.18, lw=0)
        if r == 0:
            for s_ in (rate_thresh, -rate_thresh):
                ax.axhline(s_, color="k", ls=":", lw=0.9)
            ax.text(0.005, 0.95, f"detection threshold ±{rate_thresh:g} rad/s", transform=ax.transAxes,
                    fontsize=8, va="top")
            for k, tn in enumerate(turns):
                ax.text(tn["t_centre"] - t0, 0.98, f"T{k + 1}", transform=ax.get_xaxis_transform(),
                        ha="center", va="top", fontsize=9, fontweight="bold", color=SIG_COLOR[tn["signal"]])
        if r < 2:
            ax.axhline(0, color="0.7", lw=0.8)
        ax.set_ylabel(label, fontsize=9)
        ax.grid(alpha=0.3)
        axs.append(ax)
    axs[-1].set_xlabel("time from start of the table (s)   ·   shaded = GPS window written for each turn")
    for ax in axs[:-1]:
        ax.tick_params(labelbottom=False)
    nl = sum(tn["signal"] == 1 for tn in turns)
    fig.suptitle(f"{title}   {len(turns)} turns ({nl} left, {len(turns) - nl} right)   ·   "
                 f"{os.path.basename(out_csv)}", fontsize=12)
    fig.tight_layout()
    p1 = base + "_overview.png"
    fig.savefig(p1, dpi=dpi)
    plt.close(fig)
    pngs = [p1]
    if not turns:
        return pngs

    # ---------------- per turn + comparison (plot_turns.py) ---------------- #
    nt = len(turns)
    fig, ax = plt.subplots(nt + 1, 4, figsize=(17, 3.3 * (nt + 1)), squeeze=False,
                           gridspec_kw=dict(width_ratios=[1.1, 1, 1, 1]))
    cmap = plt.get_cmap("tab10")
    for k, (tn, (a, b, sig)) in enumerate(zip(turns, windows)):
        m = in_window(a, b)
        if not m.any():
            ax[k][0].set_title(f"T{k + 1}: no GPS in the window")
            continue
        trel = t[m] - tn["t_centre"]
        xx, yy = x[m] - x[m][0], y[m] - y[m][0]
        sc = ax[k][0].scatter(xx, yy, c=v[m], s=10, cmap="viridis", zorder=3)
        ax[k][0].plot(xx, yy, lw=0.6, color="0.8", zorder=2)
        ax[k][0].plot(0, 0, "^", ms=9, color="tab:green", zorder=4)
        ax[k][0].plot(xx[-1], yy[-1], "s", ms=8, color="tab:red", zorder=4)
        ic = int(np.argmin(np.abs(trel)))
        ax[k][0].plot(xx[ic], yy[ic], "*", ms=14, color="k", zorder=5)
        ax[k][0].set_aspect("equal", adjustable="datalim")
        ax[k][0].grid(alpha=0.3)
        ax[k][0].tick_params(labelsize=7)
        fig.colorbar(sc, ax=ax[k][0], label="v (m/s)", pad=0.02)
        ax[k][0].set_title(f"T{k + 1}  signal {sig} = {SIG_NAME[sig]}   heading {tn['heading_change_deg']:+.0f}°  "
                           f"({int(m.sum())} pts)", fontsize=10, color=SIG_COLOR[sig], fontweight="bold")
        for j, (data, label, c) in enumerate(((v[m], "speed (m/s)", "tab:blue"),
                                              (yaw[m], "yaw rate (rad/s)", "tab:red"),
                                              (steer[m], "steering (deg)", "tab:purple")), start=1):
            ax[k][j].plot(trel, data, color=c)
            ax[k][j].axvline(0, color="k", ls="--", lw=0.8)
            if j > 1:
                ax[k][j].axhline(0, color="0.7", lw=0.8)
            ax[k][j].set_title(label, fontsize=9)
            ax[k][j].grid(alpha=0.3)
            ax[k][j].tick_params(labelsize=7)
        ax[k][3].set_xlabel("s from turn centre", fontsize=8)
        # comparison row
        rx, ry = entry_rotated(x[m], y[m], trel)
        c = cmap([2, 3, 4, 5, 6, 8, 9][k % 7])     # not blue/orange: those mean left/right here
        last = ax[nt]
        last[0].plot(rx - rx[0], ry - ry[0], color=c, lw=2, ls="-" if sig == 1 else "--",
                     label=f"T{k + 1} {SIG_NAME[sig]}")
        last[1].plot(trel, v[m], color=c, lw=1.2)
        last[2].plot(trel, yaw[m], color=c, lw=1.2)
        last[3].plot(trel, steer[m], color=c, lw=1.2)
    last = ax[nt]
    last[0].set_aspect("equal", adjustable="datalim")
    last[0].set_title("all turns, rotated to a common entry heading (→)", fontsize=10, fontweight="bold")
    last[0].legend(fontsize=8)
    for j, label in ((1, "speed (m/s)"), (2, "yaw rate (rad/s)"), (3, "steering (deg)")):
        last[j].set_title(f"all turns: {label}", fontsize=9)
        last[j].axvline(0, color="k", ls="--", lw=0.8)
        last[j].set_xlabel("s from turn centre", fontsize=8)
    for a_ in last:
        a_.grid(alpha=0.3)
        a_.tick_params(labelsize=7)
    fig.suptitle(f"{title}   per turn: track (▲ entry, ★ centre, ■ exit) and signals over the window written",
                 fontsize=12, y=1.0)
    fig.tight_layout()
    p2 = base + "_turns.png"
    fig.savefig(p2, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    pngs.append(p2)
    return pngs
