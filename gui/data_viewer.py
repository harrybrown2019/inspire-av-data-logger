#!/usr/bin/env python3
"""Data viewer: plot signals from a run's 20 Hz / merged / raw LeafSpy CSV files.

Shown in the GUI's "View data" tab, or on its own:
    ~/data_acquisition/code/gui/.venv/bin/python data_viewer.py [run]

Pick the run, the file (ROS 20 Hz, comma 20 Hz, LeafSpy 20 Hz, LeafSpy raw 2 Hz,
Merged) and one or more signals (searchable list; click to tick/untick).
Signals are drawn in stacked panels on a shared time axis, or overlaid in one
panel. Time is US Central clock time (CST/CDT) or seconds from the file's first row. Gaps in
the data (no row for > 1 s) are shown as breaks, not straight lines.
Matplotlib's toolbar zooms, pans and saves the picture. "From"/"To" (seconds
from the file's first row) zoom every panel to the same time window.
"""
import glob
import os
import subprocess
import sys
import time
import re
import tkinter as tk
from datetime import datetime, timezone
from zoneinfo import ZoneInfo

import customtkinter as ctk
import matplotlib
import numpy as np
import pandas as pd

matplotlib.use("TkAgg")
import matplotlib.dates as mdates  # noqa: E402
import matplotlib.ticker  # noqa: E402
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

DATA_ROOT = os.path.expanduser(os.environ.get("DRIVE_DATA", "~/data_acquisition/data"))
MAX_PANELS = 12
CENTRAL = ZoneInfo("America/Chicago")       # US Central; switches CST/CDT by itself

# Units, from ros/ROSBAG_TOPICS.md, comma/replay-and-20hz-columns.md and
# leafspy/LEAFSPY_EXTRACT_README.md. Matched against the column name with any
# "ros/", "comma/", "leafspy/" prefix and leading "/" removed; first match wins.
UNITS = [
    # ROS
    (r"dbw/(engaged|path_obstacle)$", "0/1"),
    (r"dbw/(accel_cmd|brake_cmd|brake_meas)$", "pedal 0–1"),
    (r"dbw/steering_(cmd|meas)$", "deg"),
    (r"dbw/ads_.*_v$", "V"),
    (r"speed_pid/speed_meas$", "mph"),
    (r"speed_pid/u$", "PID out (+thr / −brk)"),
    (r"/angular_velocity/[xyz]$", "rad/s"),
    (r"/linear_acceleration/[xyz]$", "m/s²"),
    (r"/orientation/[xyzw]$", "quaternion"),
    (r"(gnss_pose/pose/position|filter/positionlla/vector)/[xy]$", "deg"),
    (r"(gnss_pose/pose/position|filter/positionlla/vector)/z$", "m"),
    (r"filter/velocity/vector/[xyz]$", "m/s"),
    # comma
    (r"^(timestamp_unix|t_rel_s)$", "s"),
    (r"^log_mono_ns$", "ns"),
    (r"^v_ego_mps$", "m/s"),
    (r"^a_ego_mps2$", "m/s²"),
    (r"_deg$", "deg"),
    (r"^steer_torque_driver$", "raw CAN units"),
    (r"^(steer_pressed|standstill)$", "0/1"),
    (r"^(lat|lon)$", "deg"),
    (r"^alt_m$", "m"),
    (r"^accel(_dev)?_[xyz]$", "m/s²"),
    (r"^(gyro_[xyz]|angvel_dev_[xyz]|roll_rate|pitch_rate|yaw_rate)$", "rad/s"),
    (r"^(cmd|out)_curv$", "1/m"),
    (r"^path_y_\d+m$|^(left|right)_lane_y$", "m"),
    (r"^path_heading_\d+m$|^orient_ned_", "rad"),
    (r"^vel(_dev)?_[xyz]$", "m/s"),
    # LeafSpy
    (r"^(Lat|Long)$", "deg"),
    (r"^SOC$", "0.0001 %"),
    (r"^AHr$", "0.0001 Ah"),
    (r"^(SOH|Hx)$", "%"),
    (r"^(Pack Volts|HVolt[12]|12v Bat Volts)$", "V"),
    (r"^(Pack Amps|12v Bat Amps)$", "A"),
    (r"^RegenWh$", "Wh"),
    (r"(Temp| C)$", "°C"),
    (r"^Pack T\d F$", "°F"),
    (r"^Ambient$", "°F"),
    (r"^Torque Nm$", "N·m"),
    (r"^(Max|Min|Avg) CP mV$|^CP mV Diff$|^CP\d+$", "mV"),
    (r"^(QC|L1/L2|Gids)$", "count"),
    (r"^Odo\(km\)$", "km"),
    (r"^Motor Pwr\(w\)$", "W"),
    (r"\((\d+)w\)$", r"\1 W"),
    (r"\(0\.1MPa\)$", "0.1 MPa"),
    (r"^RPM$", "rpm"),
]


class ClockLocator(matplotlib.ticker.Locator):
    """Time ticks on round clock steps (1 s ... 1 h), at most `nb` labels across the view."""
    STEPS = [1, 2, 5, 10, 15, 20, 30, 60, 120, 300, 600, 900, 1800, 3600]

    def __init__(self, nb):
        self.nb = max(2, nb)

    def __call__(self):
        lo, hi = sorted(self.axis.get_view_interval())
        span = (hi - lo) * 86400.0                  # matplotlib dates are days
        if not np.isfinite(span) or span <= 0:
            return []
        step = next((st for st in self.STEPS if span / st <= self.nb + 1e-9), self.STEPS[-1])
        t0 = lo * 86400.0
        k = np.arange(np.ceil(t0 / step - 1e-9), np.floor(hi * 86400.0 / step + 1e-9) + 1)
        return list(k * step / 86400.0)


def unit_of(col):
    """Unit text for a column name, or "" if unknown."""
    name = re.sub(r"^(ros|comma|leafspy)/", "", col).lstrip("/")
    for pat, unit in UNITS:
        m = re.search(pat, name)
        if m:
            return m.expand(unit)
    return ""


# GPS track for the mini map: (lat column, lon column, label), first pair found in the file wins.
# The user asked for gnss_pose; files without it fall back to comma / LeafSpy positions.
GPS_COLS = [
    ("/gnss_pose/pose/position/x", "/gnss_pose/pose/position/y", "gnss_pose"),
    ("ros/gnss_pose/pose/position/x", "ros/gnss_pose/pose/position/y", "gnss_pose"),
    ("lat", "lon", "comma GPS"), ("comma/lat", "comma/lon", "comma GPS"),
    ("Lat", "Long", "LeafSpy GPS"), ("leafspy/Lat", "leafspy/Long", "LeafSpy GPS"),
]
MAP_W, MAP_H = 300, 165          # mini map size, pixels


# Camera frames for the image view: (caption, column names in ROS/comma/merged files).
CAMS = [
    ("BEV left", ("/bev/camera/left/compressed", "ros/bev/camera/left/compressed")),
    ("BEV middle", ("/bev/camera/middle/compressed", "ros/bev/camera/middle/compressed")),
    ("BEV right", ("/bev/camera/right/compressed", "ros/bev/camera/right/compressed")),
    ("comma road (narrow)", ("narrow_frame", "comma/narrow_frame")),
    ("comma wide", ("wide_frame", "comma/wide_frame")),
    ("comma driver", ("driver_monitor_frame", "comma/driver_monitor_frame")),
]
FRAME_TOL_S = 0.5                # show "no frame" if the nearest frame is further than this
_frame_cache = {}


def load_frames(path, tcol):
    """{caption: (unix times, absolute image paths)} for the camera columns in one CSV."""
    key = (path, os.path.getmtime(path))
    if key in _frame_cache:
        return _frame_cache[key]
    names = {n for _, cols in CAMS for n in cols}
    try:
        df = pd.read_csv(path, usecols=lambda c: c == tcol or c in names, dtype=str, keep_default_na=False)
    except Exception:  # noqa: BLE001  unreadable file: no frames
        return {}
    out = {}
    if tcol in df.columns:
        t = pd.to_numeric(df[tcol], errors="coerce").to_numpy(dtype=float)
        base = os.path.dirname(path)
        for cap, cols in CAMS:
            col = next((c for c in cols if c in df.columns), None)
            if col is None:
                continue
            v = df[col].to_numpy(dtype=object)
            ok = np.isfinite(t) & (v != "")
            if ok.any():
                paths = np.array([q if os.path.isabs(q) else os.path.join(base, q) for q in v[ok]], dtype=object)
                order = np.argsort(t[ok], kind="stable")
                out[cap] = (t[ok][order], paths[order])
    _frame_cache[key] = out
    return out


def track_length_m(lat, lon):
    la, lo = np.radians(lat), np.radians(lon)
    a = np.sin(np.diff(la) / 2) ** 2 + np.cos(la[:-1]) * np.cos(la[1:]) * np.sin(np.diff(lo) / 2) ** 2
    return float(np.sum(2 * 6371000 * np.arcsin(np.sqrt(np.clip(a, 0, 1)))))


def central_tz_name(t):
    return datetime.fromtimestamp(t, timezone.utc).astimezone(CENTRAL).strftime("%Z")

GAP_S = 1.0
LINE_COLORS = ["#3b82f6", "#f97316", "#22c55e", "#e11d48", "#a855f7", "#14b8a6",
               "#eab308", "#ec4899", "#64748b", "#0ea5e9", "#84cc16", "#f43f5e"]
C = {
    "bg": ("#eef2f7", "#0b1120"), "card": ("#ffffff", "#131c2e"), "border": ("#dbe3ec", "#22304a"),
    "text": ("#0f172a", "#e2e8f0"), "muted": ("#64748b", "#8b9bb4"), "accent": ("#2563eb", "#3b82f6"),
    "accent_hi": ("#1d4ed8", "#2563eb"), "soft": ("#e2e8f0", "#24324d"), "soft_hi": ("#cbd5e1", "#2e3f60"),
}


def pick_font(*names):
    import tkinter.font as tkfont
    have = set(tkfont.families())
    return next((n for n in names if n in have), "TkDefaultFont")


def run_files(run_dir):
    """[(label, path, time column)] for the files that exist in the run."""
    out = []

    def add(label, pattern, tcol, exclude_20hz=False):
        for p in sorted(glob.glob(os.path.join(run_dir, pattern))):
            if exclude_20hz and os.path.splitext(p)[0].endswith("hz"):
                continue
            out.append((f"{label}  —  {os.path.basename(p)}", p, tcol))
    add("ROS 20 Hz", "ros/ros_data_20hz.csv", "Timestamp")
    add("comma 20 Hz", "comma/*_export/comma_data_20hz_*.csv", "timestamp_unix")
    add("LeafSpy 20 Hz", "leafspy/*_20hz.csv", "timestamp_unix")
    add("LeafSpy raw (2 Hz)", "leafspy/*.csv", "epoch time", exclude_20hz=True)
    add("Merged", "merged_data_20hz.csv", "timestamp_unix")
    return out


def load_numeric(path, tcol):
    """(time seconds array, DataFrame of numeric signals). Booleans become 0/1."""
    df = pd.read_csv(path, low_memory=False)
    if tcol not in df.columns:
        tcol = next((c for c in ("timestamp_unix", "Timestamp", "epoch time") if c in df.columns), None)
        if tcol is None:
            raise ValueError("no time column (timestamp_unix / Timestamp / epoch time)")
    t = pd.to_numeric(df[tcol], errors="coerce")
    keep = t.notna()
    df, t = df[keep], t[keep].to_numpy(dtype=float)
    order = np.argsort(t, kind="stable")
    df, t = df.iloc[order].reset_index(drop=True), t[order]
    cols = {}
    for c in df.columns:
        if c == tcol:
            continue
        s = df[c]
        if s.dtype == bool or (s.dtype == object and set(s.dropna().astype(str).unique()) <= {"True", "False"}
                               and s.notna().any()):
            cols[c] = s.map({True: 1.0, False: 0.0, "True": 1.0, "False": 0.0}).astype(float)
            continue
        v = pd.to_numeric(s, errors="coerce")
        if v.notna().any():
            cols[c] = v.astype(float)
    return t, pd.DataFrame(cols)


def num(v):
    """Readable number for the min/max/mean line."""
    a = abs(v)
    if a >= 1e4:
        return f"{v:,.0f}"
    if a >= 100:
        return f"{v:.1f}"
    return f"{v:.4g}"


class SignalPicker(ctk.CTkToplevel):
    """Drop-down panel: search box + multi-select list of signals."""

    def __init__(self, viewer, anchor):
        super().__init__(viewer)
        self.viewer = viewer
        self.title("Signals")
        self.transient(viewer.winfo_toplevel())
        self.configure(fg_color=C["card"])
        F = viewer.F
        x, y = anchor.winfo_rootx(), anchor.winfo_rooty() + anchor.winfo_height() + 4
        self.geometry(f"640x640+{x}+{y}")
        top = ctk.CTkFrame(self, fg_color="transparent")
        top.pack(fill="x", padx=12, pady=(12, 6))
        self.q = tk.StringVar()
        ctk.CTkLabel(top, text="Search", text_color=C["muted"],
                     font=ctk.CTkFont(F, 13, "bold")).pack(side="left", padx=(2, 8))
        # no textvariable: CTkEntry hides its placeholder when one is set
        ent = ctk.CTkEntry(top, placeholder_text="search signals… (e.g. speed, soc, pack volts)", height=36,
                           corner_radius=10, font=ctk.CTkFont(F, 14))
        ent.pack(side="left", fill="x", expand=True)
        ent.bind("<KeyRelease>", lambda e: self.q.set(ent.get()))
        self.q.trace_add("write", lambda *a: self.fill())
        dark = ctk.get_appearance_mode() == "Dark"
        box = ctk.CTkFrame(self, fg_color="transparent")
        box.pack(fill="both", expand=True, padx=12, pady=4)
        self.lb = tk.Listbox(box, selectmode="multiple", activestyle="none", exportselection=False,
                             font=(F, 14), relief="flat", borderwidth=0, highlightthickness=0,
                             bg="#0f1729" if dark else "#f8fafc", fg="#e2e8f0" if dark else "#0f172a",
                             selectbackground="#2563eb", selectforeground="white")
        sb = ctk.CTkScrollbar(box, command=self.lb.yview, width=18, corner_radius=8,
                              button_color=("#94a3b8", "#3b4a66"), button_hover_color=("#64748b", "#52648a"))
        self.lb.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y", padx=(6, 0))
        self.lb.pack(side="left", fill="both", expand=True)
        self.lb.bind("<<ListboxSelect>>", self.on_select)
        bar = ctk.CTkFrame(self, fg_color="transparent")
        bar.pack(fill="x", padx=12, pady=(6, 12))
        self.count = ctk.CTkLabel(bar, text="", text_color=C["muted"], font=ctk.CTkFont(F, 12))
        self.count.pack(side="left")
        ctk.CTkButton(bar, text="Done", width=90, height=34, corner_radius=10, fg_color=C["accent"],
                      hover_color=C["accent_hi"], font=ctk.CTkFont(F, 13, "bold"),
                      command=self.destroy).pack(side="right")
        ctk.CTkButton(bar, text="Clear", width=80, height=34, corner_radius=10, fg_color=C["soft"],
                      hover_color=C["soft_hi"], text_color=C["text"], font=ctk.CTkFont(F, 13),
                      command=self.clear).pack(side="right", padx=8)
        self.bind("<Escape>", lambda e: self.destroy())
        self.shown = []
        self.fill()
        self.after(100, ent.focus_set)

    def fill(self):
        q = self.q.get().strip().lower()
        self.shown = [c for c in self.viewer.signals if all(w in c.lower() for w in q.split())]
        self.lb.delete(0, "end")
        for i, c in enumerate(self.shown):
            self.lb.insert("end", "  " + c)
            if c in self.viewer.selected:
                self.lb.selection_set(i)
        self.update_count()

    def on_select(self, _e=None):
        vis = set(self.shown)
        chosen = {self.shown[i] for i in self.lb.curselection()}
        sel = [c for c in self.viewer.selected if c not in vis or c in chosen]
        sel += [c for c in self.shown if c in chosen and c not in sel]
        if len(sel) > MAX_PANELS:
            sel = sel[:MAX_PANELS]
            self.fill()
        self.viewer.set_selected(sel)
        self.update_count()

    def clear(self):
        self.viewer.set_selected([])
        self.fill()

    def update_count(self):
        n = len(self.viewer.selected)
        self.count.configure(text=f"{n} selected  (max {MAX_PANELS})   ·   {len(self.shown)} of "
                                  f"{len(self.viewer.signals)} signals shown")


class DataViewer(ctk.CTkFrame):
    """The viewer as a frame: packed into the GUI's "View data" tab, or into its own window (main())."""

    def __init__(self, master=None, run=None):
        super().__init__(master, fg_color=C["bg"], corner_radius=0)
        self.F = pick_font("Ubuntu", "Noto Sans", "DejaVu Sans")
        self.files = []
        self.t = None
        self.data = None
        self.signals = []
        self.selected = []
        self.picker = None
        F = self.F

        bar = ctk.CTkFrame(self, fg_color=C["card"], corner_radius=16, border_width=1, border_color=C["border"])
        bar.pack(fill="x", padx=16, pady=(14, 8))
        # GPS mini map, top right; packed first so the control rows take the rest of the width
        map_box = ctk.CTkFrame(bar, fg_color="transparent", width=MAP_W, height=MAP_H)
        map_box.pack(side="right", padx=(8, 14), pady=10)
        map_box.pack_propagate(False)
        self.map_fig = Figure(figsize=(MAP_W / 100, MAP_H / 100), dpi=100)
        self.map_canvas = FigureCanvasTkAgg(self.map_fig, master=map_box)
        self.map_canvas.get_tk_widget().configure(highlightthickness=0, bd=0)
        self.map_canvas.get_tk_widget().pack(fill="both", expand=True)
        self.gps = None                              # (t, lat, lon, label) of the loaded file
        self.map_win_line = None
        self.map_cursor = None
        self.map_pos_text = None
        self.cursor_pos = None                       # (lat, lon) recorded at the cursor
        self.cursor_t = None                         # unix time of the yellow cursor
        self.cursor_lines = []
        self.cursor_marks = []
        self.cursor_xtext = None
        self.panel_axes = []                         # axes of each selected signal (separate panels)
        self.cell_axes = []                          # every grid cell, used or empty, in order
        self._drag_panel = None                      # index of the panel being dragged by its title
        self._drop_box = None
        self.sig_colors = {}                         # signal -> colour, kept when panels move
        self.cell_of = {}                            # signal -> grid cell index (row by row)
        self._dragging = False
        self.frames = {}
        self._img_job = None
        self._img_cache = {}                         # cell index -> (path, w, h) shown
        self.map_canvas.mpl_connect("button_press_event", self.on_map_press)
        self.map_canvas.mpl_connect("motion_notify_event", self.on_map_motion)
        self.map_canvas.mpl_connect("button_release_event", self.on_map_release)
        # Signal plot / Image view switch, just left of the map
        view_box = ctk.CTkFrame(bar, fg_color="transparent")
        view_box.pack(side="right", padx=(8, 0))
        ctk.CTkLabel(view_box, text="Bottom area shows", text_color=C["muted"],
                     font=ctk.CTkFont(F, 12)).pack(anchor="w", pady=(0, 4))
        self.view = ctk.CTkSegmentedButton(view_box, values=["Signal plot", "Image view"],
                                           font=ctk.CTkFont(F, 13, "bold"), height=40, corner_radius=10,
                                           fg_color=C["soft"], unselected_color=C["soft"],
                                           unselected_hover_color=C["soft_hi"],
                                           selected_color=("#bfdbfe", "#2563eb"),
                                           selected_hover_color=("#93c5fd", "#1d4ed8"), text_color=C["text"],
                                           command=self.set_view)
        self.view.set("Signal plot")
        self.view.pack(anchor="w")
        ctk.CTkLabel(view_box, text="drag the yellow dot on the map", text_color=C["muted"],
                     font=ctk.CTkFont(F, 11)).pack(anchor="w", pady=(4, 0))
        row = ctk.CTkFrame(bar, fg_color="transparent")
        row.pack(fill="x", padx=16, pady=(14, 6))

        def label(text):
            return ctk.CTkLabel(row, text=text, text_color=C["muted"], font=ctk.CTkFont(F, 12))
        label("Run").pack(side="left", padx=(0, 6))
        self.run_box = ctk.CTkComboBox(row, width=300, height=36, state="readonly", corner_radius=10,
                                       font=ctk.CTkFont(F, 13), dropdown_font=ctk.CTkFont(F, 13),
                                       border_color=C["border"], button_color=C["soft"],
                                       button_hover_color=C["soft_hi"], command=lambda v: self.load_run(v))
        self.run_box.pack(side="left", padx=(0, 18))
        label("File").pack(side="left", padx=(0, 6))
        self.file_box = ctk.CTkComboBox(row, width=360, height=36, state="readonly", corner_radius=10,
                                        font=ctk.CTkFont(F, 13), dropdown_font=ctk.CTkFont(F, 13),
                                        border_color=C["border"], button_color=C["soft"],
                                        button_hover_color=C["soft_hi"], command=lambda v: self.load_file(v))
        # pack the button before the box, so the box (expand) can never squeeze it out
        ctk.CTkButton(row, text="Open folder", width=120, height=36, corner_radius=10, fg_color=C["soft"],
                      hover_color=C["soft_hi"], text_color=C["text"], font=ctk.CTkFont(F, 13),
                      command=self.open_file_folder).pack(side="right", padx=(6, 0))
        self.file_box.pack(side="left", fill="x", expand=True, padx=(0, 4))   # shrinks / grows with the window

        row2 = ctk.CTkFrame(bar, fg_color="transparent")
        row2.pack(fill="x", padx=16, pady=(4, 14))
        ctk.CTkLabel(row2, text="Layout", text_color=C["muted"], font=ctk.CTkFont(F, 12)).pack(side="left", padx=(0, 6))
        seg_kw = dict(font=ctk.CTkFont(F, 12), height=32, corner_radius=10, fg_color=C["soft"],
                      unselected_color=C["soft"], unselected_hover_color=C["soft_hi"],
                      selected_color=("#bfdbfe", "#2563eb"), selected_hover_color=("#93c5fd", "#1d4ed8"),
                      text_color=C["text"])
        self.layout = ctk.CTkSegmentedButton(row2, values=["Separate panels", "One panel"],
                                             command=lambda v: self.plot(), **seg_kw)
        self.layout.set("Separate panels")
        self.layout.pack(side="left", padx=(0, 18))
        ctk.CTkLabel(row2, text="Time axis", text_color=C["muted"], font=ctk.CTkFont(F, 12)).pack(side="left", padx=(0, 6))
        self.xmode = ctk.CTkSegmentedButton(row2, values=["Clock (US Central)", "Seconds from start"],
                                            command=lambda v: self.plot(), **seg_kw)
        self.xmode.set("Clock (US Central)")
        self.xmode.pack(side="left", padx=(0, 18))
        self.info = ctk.CTkLabel(row2, text="", text_color=C["muted"], font=ctk.CTkFont(F, 12))
        self.info.pack(side="left", padx=10)
        # signals button + chips of the selected signals (own row, so the button is never squeezed out)
        row3 = ctk.CTkFrame(bar, fg_color="transparent")
        row3.pack(fill="x", padx=16, pady=(0, 12))
        self.sig_btn = ctk.CTkButton(row3, text="choose signals  ▾", width=230, height=36, corner_radius=10,
                                     fg_color=C["accent"], hover_color=C["accent_hi"],
                                     font=ctk.CTkFont(F, 13, "bold"), command=self.open_picker)
        self.sig_btn.pack(side="left", padx=(0, 12))
        self.chips = ctk.CTkFrame(row3, fg_color="transparent", height=30)
        self.chips.pack(side="left", fill="x", expand=True)

        plot_card = ctk.CTkFrame(self, fg_color=C["card"], corner_radius=16, border_width=1,
                                 border_color=C["border"])
        plot_card.pack(fill="both", expand=True, padx=16, pady=(0, 16))
        self.plot_card = plot_card
        self._build_image_card()
        self.fig = Figure(figsize=(12, 7), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_card)
        tools = ctk.CTkFrame(plot_card, fg_color="transparent")
        tools.pack(fill="x", padx=14, pady=(12, 0))
        hidden = tk.Frame(plot_card)                 # matplotlib's own toolbar, not shown
        self.toolbar = NavigationToolbar2Tk(self.canvas, hidden, pack_toolbar=False)
        self.toolbar.set_message = lambda msg: self.coords.configure(text=msg.replace("\n", "   "),
                                                                   text_color=C["muted"])
        self.tool_btns = {}
        self._setting_entries = False
        self.window = None                           # (start_s, end_s) from file start, or None = all
        for key, text, cmd in (("home", "⌂  Reset view", self.reset_view),
                               ("pan", "✥  Pan", lambda: self.tool("pan")),
                               ("zoom", "⬚  Zoom box", lambda: self.tool("zoom")),
                               ("save", "⤓  Save PNG", self.toolbar.save_figure)):
            b = ctk.CTkButton(tools, text=text, width=120, height=32, corner_radius=10, fg_color=C["soft"],
                              hover_color=C["soft_hi"], text_color=C["text"], font=ctk.CTkFont(F, 12),
                              command=cmd)
            b.pack(side="left", padx=(0, 6))
            self.tool_btns[key] = b
        ctk.CTkLabel(tools, text="From", text_color=C["muted"],
                     font=ctk.CTkFont(F, 12)).pack(side="left", padx=(14, 4))
        self.win_from = ctk.CTkEntry(tools, width=90, height=32, corner_radius=10, placeholder_text="start",
                                     font=ctk.CTkFont(F, 12))
        self.win_from.pack(side="left")
        ctk.CTkLabel(tools, text="to", text_color=C["muted"],
                     font=ctk.CTkFont(F, 12)).pack(side="left", padx=4)
        self.win_to = ctk.CTkEntry(tools, width=90, height=32, corner_radius=10, placeholder_text="end",
                                   font=ctk.CTkFont(F, 12))
        self.win_to.pack(side="left")
        ctk.CTkLabel(tools, text="s", text_color=C["muted"],
                     font=ctk.CTkFont(F, 12)).pack(side="left", padx=(4, 6))
        ctk.CTkButton(tools, text="Apply", width=70, height=32, corner_radius=10, fg_color=C["accent"],
                      hover_color=C["accent_hi"], font=ctk.CTkFont(F, 12, "bold"),
                      command=self.apply_window).pack(side="left")
        for e in (self.win_from, self.win_to):
            e.bind("<Return>", lambda _e: self.apply_window())
            e.bind("<KP_Enter>", lambda _e: self.apply_window())
        ctk.CTkLabel(tools, text="s from start", text_color=C["muted"],
                     font=ctk.CTkFont(F, 11)).pack(side="left", padx=(8, 0))
        # grid of panels: rows x columns (blank = automatic: one column)
        ctk.CTkLabel(tools, text="Grid", text_color=C["muted"],
                     font=ctk.CTkFont(F, 12)).pack(side="left", padx=(22, 4))
        self.grid_r = ctk.CTkEntry(tools, width=56, height=32, corner_radius=10, placeholder_text="rows",
                                   font=ctk.CTkFont(F, 12), justify="center")
        self.grid_r.pack(side="left")
        ctk.CTkLabel(tools, text="×", text_color=C["muted"],
                     font=ctk.CTkFont(F, 13)).pack(side="left", padx=4)
        self.grid_c = ctk.CTkEntry(tools, width=56, height=32, corner_radius=10, placeholder_text="cols",
                                   font=ctk.CTkFont(F, 12), justify="center")
        self.grid_c.pack(side="left", padx=(0, 6))
        ctk.CTkButton(tools, text="Set", width=50, height=32, corner_radius=10, fg_color=C["accent"],
                      hover_color=C["accent_hi"], font=ctk.CTkFont(F, 12, "bold"),
                      command=self.plot).pack(side="left")
        for e in (self.grid_r, self.grid_c):
            e.bind("<Return>", lambda _e: self.plot())
            e.bind("<KP_Enter>", lambda _e: self.plot())
        ctk.CTkLabel(tools, text="drag a panel's title to move it", text_color=C["muted"],
                     font=ctk.CTkFont(F, 11)).pack(side="left", padx=10)
        self.coords = ctk.CTkLabel(tools, text="", text_color=C["muted"], font=ctk.CTkFont(F, 11))
        self.coords.pack(side="right")
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=14, pady=(6, 14))
        self.canvas.mpl_connect("scroll_event", self.on_scroll)
        self.canvas.mpl_connect("button_press_event", self.on_plot_click)
        self.canvas.mpl_connect("motion_notify_event", self.on_plot_click)
        self.canvas.mpl_connect("button_release_event", self.on_plot_release)
        # keys go to the window; they act only while the viewer is shown (not on the Collect data tab)
        top = self.winfo_toplevel()
        for seq, fn in (("<Left>", lambda e: self.step(-1, e)), ("<Right>", lambda e: self.step(1, e)),
                        ("<space>", self.toggle_play),
                        ("<Escape>", lambda e: self.picker and self.picker.winfo_exists() and self.picker.destroy())):
            top.bind(seq, lambda e, fn=fn: fn(e) if self.winfo_ismapped() else None, add="+")

        self.set_runs(run)

    def set_runs(self, run=None):
        """Re-read the run folders and load `run` (default: the newest)."""
        runs = sorted((d for d in os.listdir(DATA_ROOT) if os.path.isdir(os.path.join(DATA_ROOT, d))),
                      reverse=True) if os.path.isdir(DATA_ROOT) else []
        self.run_box.configure(values=runs or [""])
        if run and run in runs:
            self.run_box.set(run)
        elif runs:
            self.run_box.set(runs[0])
        self.load_run(self.run_box.get())

    # ---------------------------------------------------------------- data
    def load_run(self, run):
        self.files = run_files(os.path.join(DATA_ROOT, run)) if run else []
        labels = [f[0] for f in self.files]
        self.file_box.configure(values=labels or ["(no CSV files in this run)"])
        self.file_box.set(labels[-1] if labels else "(no CSV files in this run)")   # merged first if present
        if labels:
            self.load_file(self.file_box.get())
        else:
            self.t, self.data, self.signals = None, None, []
            self.gps = None
            self.draw_map()
            self.set_selected([])

    def open_file_folder(self):
        """File manager on the folder that holds the selected file (the run folder if there is none)."""
        f = next((f for f in self.files if f[0] == self.file_box.get()), None)
        run = self.run_box.get()
        path = os.path.dirname(f[1]) if f else (os.path.join(DATA_ROOT, run) if run else DATA_ROOT)
        if os.path.isdir(path):
            subprocess.Popen(["xdg-open", path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             start_new_session=True)

    def load_file(self, label):
        self.stop_play()
        f = next((f for f in self.files if f[0] == label), None)
        if not f:
            return
        try:
            self.t, self.data = load_numeric(f[1], f[2])
        except Exception as e:  # show, don't crash the GUI
            self.t, self.data, self.signals = None, None, []
            self.gps = None
            self.draw_map()
            self.info.configure(text=f"cannot read {os.path.basename(f[1])}: {e}")
            self.set_selected([])
            return
        self.signals = list(self.data.columns)
        self.gps = None
        for la, lo, lab in GPS_COLS:
            if la in self.data.columns and lo in self.data.columns:
                lat = self.data[la].to_numpy(dtype=float)
                lon = self.data[lo].to_numpy(dtype=float)
                ok = (np.isfinite(lat) & np.isfinite(lon) & (np.abs(lat) > 1e-6) & (np.abs(lon) > 1e-6)
                      & (np.abs(lat) <= 90) & (np.abs(lon) <= 180))
                if ok.sum() >= 2:
                    self.gps = (self.t[ok], lat[ok], lon[ok], lab)
                    break
        self.load_frame_sources(f)
        if self.cursor_t is None or not (self.t[0] <= self.cursor_t <= self.t[-1]):
            self.cursor_t = float(self.gps[0][0] if self.gps else self.t[0])
        self.draw_map()          # file loaded
        self.refresh_cursor()
        dt = np.median(np.diff(self.t)) if len(self.t) > 2 else float("nan")
        span = self.t[-1] - self.t[0] if len(self.t) else 0
        self.info.configure(text=f"{len(self.t):,} rows  ·  {len(self.signals)} numeric signals  ·  "
                                 f"{span:.1f} s  ·  ~{1 / dt:.1f} Hz" if dt and dt == dt and dt > 0 else "")
        self.set_selected([s for s in self.selected if s in self.signals])
        if self.picker is not None and self.picker.winfo_exists():
            self.picker.fill()

    def color_of(self, sig):
        """Each signal keeps its colour while selected, wherever its panel is moved."""
        if sig not in self.sig_colors:
            used = set(self.sig_colors.values())
            free = [c for c in LINE_COLORS if c not in used]
            self.sig_colors[sig] = free[0] if free else LINE_COLORS[len(self.sig_colors) % len(LINE_COLORS)]
        return self.sig_colors[sig]

    def set_selected(self, sel):
        self.selected = list(sel)
        self.sig_colors = {k: v for k, v in self.sig_colors.items() if k in self.selected}
        self.cell_of = {k: v for k, v in self.cell_of.items() if k in self.selected}
        n = len(self.selected)
        self.sig_btn.configure(text=f"{n} signal{'s' if n != 1 else ''} selected  ▾" if n else "choose signals  ▾")
        for w in self.chips.winfo_children():
            w.destroy()
        if not self.selected:
            ctk.CTkLabel(self.chips, text="no signals selected", text_color=C["muted"],
                         font=ctk.CTkFont(self.F, 12)).pack(side="left")
        for i, sig in enumerate(self.selected):
            ctk.CTkLabel(self.chips, text=f"  ●  {sig}  ", fg_color=C["soft"], corner_radius=12, height=26,
                         text_color=self.color_of(sig),
                         font=ctk.CTkFont(self.F, 12, "bold")).pack(side="left", padx=(0, 6))
        self.plot()

    def open_picker(self):
        if self.picker is not None and self.picker.winfo_exists():
            self.picker.lift()
            return
        if not self.signals:
            return
        self.picker = SignalPicker(self, self.sig_btn)

    # ---------------------------------------------------------------- time window
    def apply_window(self):
        """Zoom all panels to From..To seconds (blank From = file start, blank To = file end)."""
        if self.t is None or not len(self.t):
            return
        span = float(self.t[-1] - self.t[0])
        try:
            a = float(self.win_from.get().strip() or 0)
            b = float(self.win_to.get().strip() or span)
        except ValueError:
            self.coords.configure(text="From / To must be numbers (seconds)", text_color="#ef4444")
            return
        if b <= a:
            self.coords.configure(text="To must be larger than From", text_color="#ef4444")
            return
        self.coords.configure(text=f"showing {a:g} – {b:g} s of {span:.1f} s", text_color=C["muted"])
        self.window = (a, b)
        self.update_map_window()
        self.set_xlim_seconds(a, b)
        self.canvas.draw_idle()

    def reset_view(self):
        self.window = None
        self.update_map_window()
        for e in (self.win_from, self.win_to):
            e.delete(0, "end")
        self.coords.configure(text="", text_color=C["muted"])
        self.plot()
        self.toolbar.update()                    # forget the old pan/zoom history

    def _to_x(self, sec):
        """Seconds from file start -> x value of the current axis."""
        if self.xmode.get().startswith("Clock"):
            return mdates.date2num(np.datetime64(int(round((self.t[0] + sec) * 1e6)), "us"))
        return sec

    def _from_x(self, x):
        if self.xmode.get().startswith("Clock"):
            return (x - self._to_x(0.0)) * 86400.0
        return x

    def set_xlim_seconds(self, a, b):
        axes = self.panel_axes or self.cell_axes[:1]       # used panels only (not empty grid cells)
        if axes and self.t is not None and self.selected:
            axes[0].set_xlim(self._to_x(a), self._to_x(b))     # panels share x
            lo, hi = self._to_x(a), self._to_x(b)
            for ax in axes:                                     # fit y to what is visible
                ys = []
                for ln in ax.get_lines():
                    x = ln.get_xdata()
                    x = mdates.date2num(x) if np.issubdtype(np.asarray(x).dtype, np.datetime64) else np.asarray(x, float)
                    y = np.asarray(ln.get_ydata(), float)[(x >= lo) & (x <= hi)]
                    ys.append(y[np.isfinite(y)])
                ys = np.concatenate(ys) if ys else np.array([])
                if ys.size:
                    y0, y1 = ys.min(), ys.max()
                    pad = (y1 - y0) * 0.06 or max(abs(y0) * 0.01, 0.05)
                    ax.set_ylim(y0 - pad, y1 + pad)

    def on_xlim(self, ax):
        """Mouse zoom / pan / scroll: show the visible window in the From / To boxes."""
        if self._setting_entries or self.t is None:
            return
        lo, hi = (self._from_x(v) for v in ax.get_xlim())
        self.window = (lo, hi)                   # keep it when signals / layout change
        self.update_map_window()
        self._setting_entries = True
        for e, v in ((self.win_from, lo), (self.win_to, hi)):
            e.delete(0, "end")
            e.insert(0, f"{v:.2f}")
        self._setting_entries = False

    # ---------------------------------------------------------------- GPS mini map
    def draw_map(self):
        dark = ctk.get_appearance_mode() == "Dark"
        bg, fg = ("#131c2e", "#8b9bb4") if dark else ("#ffffff", "#64748b")
        self.map_fig.clear()
        self.map_fig.set_facecolor(bg)
        self.map_canvas.get_tk_widget().configure(bg=bg)
        ax = self.map_fig.add_axes([0.02, 0.02, 0.96, 0.72])
        ax.set_facecolor(bg)
        ax.set_xticks([]); ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color("#24324d" if dark else "#e2e8f0")
        self.map_win_line = None
        self.map_cursor = None
        self.map_pos_text = None
        if self.gps is None:
            ax.text(0.5, 0.5, "no GPS in this file", ha="center", va="center", color=fg,
                    fontsize=8, transform=ax.transAxes)
            self.map_fig.text(0.02, 0.97, "GPS track", color=fg, fontsize=8, va="top")
            self.map_canvas.draw_idle()
            return
        t, lat, lon, lab = self.gps
        ax.plot(lon, lat, color="#64748b", linewidth=1.2, solid_capstyle="round")
        self.map_win_line, = ax.plot([], [], color="#3b82f6", linewidth=2.4, solid_capstyle="round")
        ax.plot(lon[0], lat[0], "o", color="#22c55e", markersize=5, zorder=5)
        ax.plot(lon[-1], lat[-1], "s", color="#ef4444", markersize=4.5, zorder=5)
        # equal metres per pixel both ways; datalim widens the short side to fill the box
        ax.set_aspect(1 / max(np.cos(np.radians(np.mean(lat))), 1e-3), adjustable="datalim")
        ax.margins(0.08)
        if max(np.ptp(lat), np.ptp(lon)) < 2e-5:     # parked: keep about 4 m around the point
            ax.update_datalim([(lon.min() - 2e-5, lat.min() - 2e-5), (lon.max() + 2e-5, lat.max() + 2e-5)])
            ax.autoscale_view()
        self.map_cursor, = ax.plot([], [], "o", color="#facc15", markeredgecolor="#0b1120",
                                   markeredgewidth=1.5, markersize=10, zorder=8)
        km = track_length_m(lat, lon) / 1000
        self.map_fig.text(0.02, 0.98, f"{lab}  ·  track {km:.2f} km", color=fg, fontsize=8.5, va="top")
        self.map_pos_text = self.map_fig.text(0.02, 0.87, "", color="#facc15", fontsize=9,
                                              fontweight="bold", va="top")
        self.update_map_window()
        self.refresh_cursor()

    # ---------------------------------------------------------------- cursor (map dot / plot line)
    def _nearest_gps(self, x, y):
        t, lat, lon, _ = self.gps
        k = np.cos(np.radians(lat[0]))
        d2 = ((lon - x) * k) ** 2 + (lat - y) ** 2
        near = np.where(d2 <= d2.min() * 2.25 + 1e-14)[0]   # where the path passes twice,
        if self.cursor_t is not None and len(near) > 1:      # stay on the pass closest in time
            return int(near[np.argmin(np.abs(t[near] - self.cursor_t))])
        return int(np.argmin(d2))

    def on_map_press(self, ev):
        if self.gps is None or ev.inaxes is None or ev.button != 1:
            return
        self._dragging = True
        self.set_cursor(float(self.gps[0][self._nearest_gps(ev.xdata, ev.ydata)]))

    def on_map_motion(self, ev):
        if self._dragging and self.gps is not None and ev.inaxes is not None:
            self.set_cursor(float(self.gps[0][self._nearest_gps(ev.xdata, ev.ydata)]))

    def on_map_release(self, _ev):
        self._dragging = False

    def _title_hit(self, ev):
        """Index of the panel whose title strip (just above the axes) is at the mouse, or None."""
        for i, ax in enumerate(self.panel_axes):
            bb = ax.get_window_extent()
            if bb.x0 <= ev.x <= bb.x1 and bb.y1 <= ev.y <= bb.y1 + 44:
                return i
        return None

    def _cell_at(self, ev):
        for i, ax in enumerate(self.cell_axes):
            bb = ax.get_window_extent()
            if bb.x0 <= ev.x <= bb.x1 and bb.y0 <= ev.y <= bb.y1 + 44:
                return i
        return None

    def on_plot_click(self, ev):
        """Drag a panel title = move that panel. Otherwise click / drag in a panel (Pan and
        Zoom off) moves the cursor there."""
        if str(self.toolbar.mode) or self.t is None:
            return
        if ev.name == "button_press_event" and ev.button == 1 and len(self.cell_axes) > 1 and self.panel_axes:
            hit = self._title_hit(ev)
            if hit is not None:
                self._drag_panel = hit
                self.canvas.get_tk_widget().configure(cursor="fleur")
                self._show_drop(self.cell_of.get(self.selected[hit], hit))
                return
        if self._drag_panel is not None:
            if ev.name == "motion_notify_event":
                cell = self._cell_at(ev)
                if cell is not None:
                    self._show_drop(cell)
            return
        if ev.button == 1 and ev.inaxes is not None:
            self.set_cursor(self.t[0] + self._from_x(ev.xdata))

    def _show_drop(self, cell):
        """Outline the grid cell the dragged panel would go to."""
        from matplotlib.patches import Rectangle
        bb = self.cell_axes[cell].get_position()
        if self._drop_box is None or self._drop_box.figure is None:
            self._drop_box = Rectangle((0, 0), 0, 0, transform=self.fig.transFigure, fill=False,
                                       ec="#facc15", lw=2, ls="--", zorder=20)
            self.fig.add_artist(self._drop_box)
        self._drop_box.set_bounds(bb.x0 - 0.004, bb.y0 - 0.006, bb.width + 0.008, bb.height + 0.05)
        self._drop_target = cell
        self.canvas.draw_idle()

    def on_plot_release(self, ev):
        if self._drag_panel is None:
            return
        src, dst = self._drag_panel, getattr(self, "_drop_target", self._drag_panel)
        self._drag_panel = None
        self.canvas.get_tk_widget().configure(cursor="")
        if self._drop_box is not None:
            self._drop_box.remove()
            self._drop_box = None
        sig = self.selected[src]
        here = self.cell_of.get(sig)
        if dst == here:
            self.canvas.draw_idle()
            return
        other = next((k for k, v in self.cell_of.items() if v == dst and k in self.selected), None)
        if other is not None:                     # dropped on another panel: swap the two
            self.cell_of[other] = here
        self.cell_of[sig] = dst                   # dropped on an empty cell: just move there
        self.plot()

    def grid_shape(self, n):
        """(rows, cols, note) for n panels from the Grid boxes; blank = automatic (one column)."""
        def val(e):
            v = e.get().strip()
            if not v:
                return None
            if not v.isdigit() or not 1 <= int(v) <= 12:
                raise ValueError
            return int(v)
        try:
            r, c = val(self.grid_r), val(self.grid_c)
        except ValueError:
            return n, 1, "Grid: rows and cols must be whole numbers 1-12 (blank = automatic)"
        if r is None and c is None:
            return n, 1, ""
        if c is None:
            c = -(-n // r)
        if r is None:
            r = -(-n // c)
        if r * c < n:
            r = -(-n // c)
            return r, c, f"Grid: {n} signals need {r} rows with {c} columns, so {r} rows are shown"
        return r, c, ""

    def step(self, n, ev=None):
        if ev is not None and isinstance(ev.widget, tk.Entry):
            return                                     # arrows edit the From / To text
        if self.t is None or self.cursor_t is None:
            return
        i = int(np.clip(np.searchsorted(self.t, self.cursor_t - 1e-6) + n, 0, len(self.t) - 1))
        self.set_cursor(float(self.t[i]))

    def set_cursor(self, t):
        if self.t is None:
            return
        self.cursor_t = float(np.clip(t, self.t[0], self.t[-1]))
        self.refresh_cursor()

    def refresh_cursor(self):
        if self.cursor_t is None or self.t is None:
            return
        if self.map_cursor is not None and self.gps is not None:
            gt, lat, lon, _ = self.gps
            i = int(np.clip(np.searchsorted(gt, self.cursor_t), 0, len(gt) - 1))
            if i > 0 and abs(gt[i - 1] - self.cursor_t) < abs(gt[i] - self.cursor_t):
                i -= 1
            self.map_cursor.set_data([lon[i]], [lat[i]])
            self.cursor_pos = (lat[i], lon[i])
            if self.map_pos_text is not None:
                self.map_pos_text.set_text(f"●  {lat[i]:.6f}, {lon[i]:.6f}")
            self.map_canvas.draw_idle()
        if self.cursor_lines and self.view.get() == "Signal plot":
            x = self._to_x(self.cursor_t - self.t[0])
            for ln in self.cursor_lines:
                ln.set_xdata([x, x])
            self._place_cursor_marks()
            self.canvas.draw_idle()
        self.cursor_label.configure(text=self.cursor_text())
        if self.view.get() == "Image view":
            self.schedule_images()

    def _place_cursor_marks(self):
        """Move the value labels and the time tag to the cursor."""
        if self.cursor_t is None or self.t is None or not getattr(self, "cursor_marks", None):
            return
        x = self._to_x(self.cursor_t - self.t[0])
        i = int(np.clip(np.searchsorted(self.t, self.cursor_t), 0, len(self.t) - 1))
        if i > 0 and abs(self.t[i - 1] - self.cursor_t) < abs(self.t[i] - self.cursor_t):
            i -= 1
        near = abs(self.t[i] - self.cursor_t) <= GAP_S        # no value across a logging gap
        for ax, col, dot, ann in self.cursor_marks:
            y = float(self.data[col].iat[i]) if near else float("nan")
            ok = np.isfinite(y)
            dot.set_visible(ok)
            ann.set_visible(ok)
            if not ok:
                continue
            lo, hi = ax.get_xlim()
            right = hi > lo and (x - lo) / (hi - lo) > 0.8       # near the right edge: label on the left
            unit = unit_of(col)
            dot.set_data([x], [y])
            ann.xy = (x, y)
            ann.set_text(f"{num(y)} {unit}".strip())
            ann.set_position((-10, 8) if right else (10, 8))
            ann.set_ha("right" if right else "left")
        if self.cursor_xtext is not None:
            if self.xmode.get().startswith("Clock"):
                ct = datetime.fromtimestamp(self.cursor_t, timezone.utc).astimezone(CENTRAL)
                label = f"{ct:%H:%M:%S}.{ct.microsecond // 10000:02d}"
            else:
                label = f"{self.cursor_t - self.t[0]:.2f} s"
            for tag in self.cursor_xtext:
                tag.xy = (x, 0)
                tag.set_text(label)

    def cursor_text(self):
        if self.cursor_t is None or self.t is None:
            return ""
        ct = datetime.fromtimestamp(self.cursor_t, timezone.utc).astimezone(CENTRAL)
        pos = ""
        if self.gps is not None and self.cursor_pos is not None:
            pos = f"   ·   {self.cursor_pos[0]:.6f}, {self.cursor_pos[1]:.6f}"
        return (f"{ct:%H:%M:%S}.{ct.microsecond // 1000:03d} {ct:%Z}   ·   "
                f"{self.cursor_t - self.t[0]:.2f} s from file start{pos}")

    # ---------------------------------------------------------------- image view
    def _build_image_card(self):
        F = self.F
        card = ctk.CTkFrame(self, fg_color=C["card"], corner_radius=16, border_width=1, border_color=C["border"])
        self.img_card = card
        top = ctk.CTkFrame(card, fg_color="transparent")
        top.pack(fill="x", padx=14, pady=(12, 0))
        def nav(text, n):
            ctk.CTkButton(top, text=text, width=96, height=32, corner_radius=10, fg_color=C["soft"],
                          hover_color=C["soft_hi"], text_color=C["text"], font=ctk.CTkFont(F, 12),
                          command=lambda: self.step(n)).pack(side="left", padx=(0, 6))
        nav("◀◀  1 s", -20)
        nav("◀  frame", -1)
        self.play_btn = ctk.CTkButton(top, text="▶  Play", width=110, height=32, corner_radius=10,
                                      fg_color=C["accent"], hover_color=C["accent_hi"],
                                      font=ctk.CTkFont(F, 13, "bold"), command=self.toggle_play)
        self.play_btn.pack(side="left", padx=(0, 6))
        nav("frame  ▶", 1)
        nav("1 s  ▶▶", 20)
        ctk.CTkLabel(top, text="Speed", text_color=C["muted"],
                     font=ctk.CTkFont(F, 12)).pack(side="left", padx=(12, 6))
        self.speed = ctk.CTkSegmentedButton(top, values=["0.25×", "0.5×", "1×", "2×", "4×"],
                                            font=ctk.CTkFont(F, 12), height=32, corner_radius=10,
                                            fg_color=C["soft"], unselected_color=C["soft"],
                                            unselected_hover_color=C["soft_hi"],
                                            selected_color=("#bfdbfe", "#2563eb"),
                                            selected_hover_color=("#93c5fd", "#1d4ed8"), text_color=C["text"])
        self.speed.set("1×")
        self.speed.pack(side="left")
        self._play_job = None
        self._play_last = None
        self.cursor_label = ctk.CTkLabel(top, text="", text_color=C["text"], font=ctk.CTkFont(F, 14, "bold"))
        self.cursor_label.pack(side="left", padx=14)
        ctk.CTkLabel(top, text="drag the map dot  ·  ← → step  ·  space = play / pause",
                     text_color=C["muted"], font=ctk.CTkFont(F, 11)).pack(side="right")
        grid = ctk.CTkFrame(card, fg_color="transparent")
        grid.pack(fill="both", expand=True, padx=10, pady=(8, 12))
        self.img_grid = grid
        self.cells = []
        for i, (cap, _) in enumerate(CAMS):
            r, c = divmod(i, 3)
            grid.rowconfigure(r, weight=1, uniform="r")
            grid.columnconfigure(c, weight=1, uniform="c")
            cell = ctk.CTkFrame(grid, fg_color=("#f1f5f9", "#0b1120"), corner_radius=12)
            cell.grid(row=r, column=c, sticky="nsew", padx=4, pady=4)
            cell.pack_propagate(False)
            capl = ctk.CTkLabel(cell, text=cap, text_color=C["muted"], font=ctk.CTkFont(F, 12), anchor="w")
            capl.pack(fill="x", padx=10, pady=(6, 0))
            # plain tk.Label: pasting into a reused PhotoImage is ~20x faster than a new CTkImage
            img = tk.Label(cell, text="", bd=0, highlightthickness=0, font=(F, 12))
            img.pack(fill="both", expand=True, padx=6, pady=(2, 6))
            img._photo = None
            self.cells.append((cap, capl, img))
        grid.bind("<Configure>", lambda e: (self._img_cache.clear(), self.schedule_images()))

    # ---------------------------------------------------------------- playback
    def toggle_play(self, ev=None):
        if ev is not None and isinstance(ev.widget, tk.Entry):
            return
        if self._play_job is not None:
            self.stop_play()
            return
        if self.t is None or self.cursor_t is None:
            return
        if self.cursor_t >= self.t[-1] - 1e-3:       # at the end: play again from the start
            self.set_cursor(float(self.t[0]))
        self._play_last = time.monotonic()
        self.play_btn.configure(text="❚❚  Pause")
        self._play_job = self.after(40, self._play_tick)

    def stop_play(self):
        if self._play_job is not None:
            self.after_cancel(self._play_job)
            self._play_job = None
        try:
            self.play_btn.configure(text="▶  Play")
        except tk.TclError:                            # window already closed
            pass

    def _play_tick(self):
        """Advance the cursor by elapsed wall time x speed, so 1x is real time even if
        drawing can't keep up (frames are skipped, not slowed down)."""
        self._play_job = None
        if self.t is None or self.cursor_t is None or not self.winfo_exists():
            self.stop_play()
            return
        now = time.monotonic()
        speed = float(self.speed.get().rstrip("×"))
        t = self.cursor_t + (now - self._play_last) * speed
        self._play_last = now
        if t >= self.t[-1]:
            self.set_cursor(float(self.t[-1]))
            self.stop_play()
            return
        self.set_cursor(t)
        self._play_job = self.after(40, self._play_tick)

    def set_view(self, v):
        if v == "Image view":
            self.plot_card.pack_forget()
            self.img_card.pack(fill="both", expand=True, padx=16, pady=(0, 16))
            self.schedule_images()
        else:
            self.img_card.pack_forget()
            self.plot_card.pack(fill="both", expand=True, padx=16, pady=(0, 16))
            self.refresh_cursor()

    def load_frame_sources(self, f):
        """Frames from the chosen file; cameras it lacks come from the run's ROS / comma 20 Hz files."""
        self.frames = dict(load_frames(f[1], f[2]))
        for prefix in ("ROS 20 Hz", "comma 20 Hz"):
            src = next((x for x in self.files if x[0].startswith(prefix)), None)
            if src and src[1] != f[1]:
                for cap, v in load_frames(src[1], src[2]).items():
                    self.frames.setdefault(cap, v)
        self._img_cache.clear()

    def schedule_images(self):
        if self._img_job is None:                    # coalesce bursts of drag events
            self._img_job = self.after(30, self.show_images)

    def show_images(self):
        self._img_job = None
        if self.view.get() != "Image view":
            return
        from PIL import Image, ImageTk
        from concurrent.futures import ThreadPoolExecutor
        if not hasattr(self, "_pool"):
            self._pool = ThreadPoolExecutor(max_workers=6)
        dark = ctk.get_appearance_mode() == "Dark"
        cell_bg, muted = ("#0b1120", "#8b9bb4") if dark else ("#f1f5f9", "#64748b")
        cw = max(self.img_grid.winfo_width() // 3 - 30, 80)
        ch = max(self.img_grid.winfo_height() // 2 - 50, 60)

        def blank(lbl, text):
            lbl.configure(image="", text=text, bg=cell_bg, fg=muted)
            lbl._photo = None

        todo = []                                    # (cell index, path) to decode
        for i, (cap, capl, lbl) in enumerate(self.cells):
            lbl.configure(bg=cell_bg)
            fr = self.frames.get(cap)
            if fr is None or self.cursor_t is None:
                capl.configure(text=f"{cap}   ·   not in this run")
                blank(lbl, "no frames")
                self._img_cache.pop(i, None)
                continue
            t, paths = fr
            j = int(np.clip(np.searchsorted(t, self.cursor_t), 0, len(t) - 1))
            if j > 0 and abs(t[j - 1] - self.cursor_t) < abs(t[j] - self.cursor_t):
                j -= 1
            if abs(t[j] - self.cursor_t) > FRAME_TOL_S:
                capl.configure(text=f"{cap}   ·   no frame within {FRAME_TOL_S:g} s")
                blank(lbl, "no frame at this time")
                self._img_cache.pop(i, None)
                continue
            name = os.path.basename(paths[j])
            stem = os.path.splitext(name)[0]
            if stem.isdigit() and len(stem) >= 18:   # BEV frames are named by capture time (ns)
                dt = int(stem) / 1e9 - self.cursor_t
                capl.configure(text=f"{cap}   ·   taken {dt * 1000:+.0f} ms from cursor   ·   {name}")
            else:                                    # comma: frame number only
                capl.configure(text=f"{cap}   ·   nearest 20 Hz row   ·   {name}")
            if self._img_cache.get(i) != (paths[j], cw, ch):
                todo.append((i, paths[j]))

        def decode(path):
            im = Image.open(path)
            im.draft("RGB", (cw, ch))                # fast JPEG downscale while decoding
            im = im.convert("RGB")
            im.thumbnail((cw, ch))
            return im

        futures = [(i, path, self._pool.submit(decode, path)) for i, path in todo]   # 6 in parallel
        for i, path, fut in futures:
            lbl = self.cells[i][2]
            try:
                im = fut.result()
            except Exception as e:  # noqa: BLE001  missing / broken file
                blank(lbl, f"cannot open image:\n{e}")
                self._img_cache.pop(i, None)
                continue
            ph = lbl._photo
            if ph is None or (ph.width(), ph.height()) != im.size:
                ph = ImageTk.PhotoImage(im)
                lbl._photo = ph
                lbl.configure(image=ph, text="")
            else:
                ph.paste(im)                         # reuse: ~0.5 ms instead of ~11 ms
            self._img_cache[i] = (path, cw, ch)

    def update_map_window(self):
        """Highlight the part of the track inside the plotted time range (From / To)."""
        if self.map_win_line is None or self.gps is None:
            return
        t, lat, lon, _ = self.gps
        if self.window:
            a, b = (self.t[0] + w for w in self.window)
            m = (t >= a) & (t <= b)
        else:
            m = np.zeros(len(t), bool)
        self.map_win_line.set_data(lon[m], lat[m])
        self.map_canvas.draw_idle()

    # ---------------------------------------------------------------- toolbar
    def tool(self, which):
        getattr(self.toolbar, which)()           # toggles matplotlib's pan / zoom mode
        mode = str(self.toolbar.mode).lower()
        for key in ("pan", "zoom"):
            on = key in mode
            self.tool_btns[key].configure(fg_color=C["accent"] if on else C["soft"],
                                          text_color="white" if on else C["text"])

    def on_scroll(self, ev):
        """Mouse wheel zooms the time axis around the cursor."""
        if ev.inaxes is None:
            return
        ax = ev.inaxes
        lo, hi = ax.get_xlim()
        f = 0.8 if ev.button == "up" else 1.25
        x = ev.xdata
        ax.set_xlim(x - (x - lo) * f, x + (hi - x) * f)
        self.canvas.draw_idle()

    # ---------------------------------------------------------------- plot
    def plot(self):
        dark = ctk.get_appearance_mode() == "Dark"
        bg, fg, grid = ("#131c2e", "#cbd5e1", "#24324d") if dark else ("#ffffff", "#334155", "#e2e8f0")
        self.fig.clear()
        self.fig.set_facecolor(bg)
        self.canvas.get_tk_widget().configure(bg=bg)
        self.cursor_lines, self.cursor_marks, self.cursor_xtext = [], [], None
        self.panel_axes, self.cell_axes, self._drop_box = [], [], None
        if self.data is None or not self.selected:
            ax = self.fig.add_subplot(111)
            ax.set_facecolor(bg)
            ax.axis("off")
            ax.text(0.5, 0.5, "Choose a file and one or more signals" if self.data is not None
                    else "No data", ha="center", va="center", color=fg, fontsize=28, transform=ax.transAxes)
            self.canvas.draw_idle()
            return
        clock = self.xmode.get().startswith("Clock")
        t = self.t
        x = pd.to_datetime(t, unit="s").to_numpy() if clock else t - t[0]
        gaps = np.where(np.diff(t) > GAP_S)[0] + 1      # break lines across logging gaps

        def series(col):
            y = self.data[col].to_numpy(dtype=float)
            if len(gaps):
                xi = np.insert(x, gaps, x[gaps - 1] + (x[gaps] - x[gaps - 1]) / 2 if clock
                               else (x[gaps - 1] + x[gaps]) / 2)
                return xi, np.insert(y, gaps, np.nan)
            return x, y

        one = self.layout.get() == "One panel"
        note = ""
        if one:
            rows, cols = 1, 1
        else:
            rows, cols, note = self.grid_shape(len(self.selected))
        if note:
            self.coords.configure(text=note, text_color="#f59e0b")
        # no sharex here: empty cells must not join the shared time axis (an empty leader made the
        # axis fall back to matplotlib's 1970 default); used panels are linked below
        grid_axes = self.fig.subplots(rows, cols, squeeze=False)
        cells = [grid_axes[r, c] for r in range(rows) for c in range(cols)]      # row by row
        if one:
            used = {0}
            axes = [cells[0]]
        else:
            # keep each signal in its cell; new signals (or ones outside a smaller grid) take free cells
            ncell = len(cells)
            place = {}
            for sig in self.selected:
                c = self.cell_of.get(sig)
                if c is not None and c < ncell and c not in place.values():
                    place[sig] = c
            free = [c for c in range(ncell) if c not in place.values()]
            for sig in self.selected:
                if sig not in place:
                    place[sig] = free.pop(0)
            self.cell_of.update(place)
            used = set(place.values())
            axes = [cells[place[sig]] for sig in self.selected]      # in selected order
        for ax in axes[1:]:
            ax.sharex(axes[0])                    # one time axis for every used panel
        self.cell_axes = cells
        self.panel_axes = [] if one else list(axes)
        for ax in [cells[k] for k in range(len(cells)) if k not in used]:   # empty: dashed outline, drop target
            from matplotlib.patches import FancyBboxPatch
            ax.set_facecolor(bg)
            ax.axis("off")
            ax.add_patch(FancyBboxPatch((0.01, 0.02), 0.98, 0.96, boxstyle="round,pad=0,rounding_size=0.02",
                                        transform=ax.transAxes, fill=False, ec=grid, lw=1.2, ls="--"))
            ax.text(0.5, 0.5, "empty", transform=ax.transAxes, ha="center", va="center", color=fg,
                    alpha=0.45, fontsize=22)
        for i, col in enumerate(self.selected):
            ax = axes[0 if one else i]
            xs, ys = series(col)
            unit = unit_of(col)
            ax.plot(xs, ys, color=self.color_of(col), linewidth=1.3,
                    label=f"{col}  [{unit}]" if unit else col)
            if not one:
                ax.set_ylabel(unit, color=fg, fontsize=18)
                finite = ys[np.isfinite(ys)]
                stats = (f"min {num(finite.min())}   max {num(finite.max())}   mean {num(finite.mean())}"
                         if finite.size else "no values")
                ax.set_title(f"{col}", loc="left", color=fg, fontsize=20, fontweight="bold", pad=8)
                if cols == 1:
                    ax.set_title(stats, loc="right", color=fg, fontsize=12.5, alpha=0.75, pad=8)
                else:                             # narrow panel: stats inside, top right, so the title fits
                    ax.text(0.99, 0.97, stats.replace("   ", "  ·  "), transform=ax.transAxes, ha="right",
                            va="top", color=fg, fontsize=10, alpha=0.85, zorder=9,
                            bbox=dict(boxstyle="round,pad=0.3", fc=bg, ec=grid, alpha=0.85))
        for ax in axes:
            ax.set_facecolor(bg)
            ax.grid(True, color=grid, linewidth=0.8)
            ax.tick_params(colors=fg, labelsize=12.5)
            ax.ticklabel_format(axis="y", useOffset=False, style="plain")
            for side in ("top", "right"):
                ax.spines[side].set_visible(False)
            for side in ("left", "bottom"):
                ax.spines[side].set_color(grid)
        if one:
            units = {unit_of(c) for c in self.selected}
            if len(units) == 1:
                axes[0].set_ylabel(units.pop(), color=fg, fontsize=18)
            leg = axes[0].legend(loc="upper left", fontsize=18, frameon=True)
            leg.get_frame().set_facecolor(bg)
            leg.get_frame().set_edgecolor(grid)
            for txt in leg.get_texts():
                txt.set_color(fg)
        # the lowest used panel of each column shows the time axis (a column may end in empty cells)
        bottoms = []
        for c in range(cols):
            col_used = [k for k in range(c, len(cells), cols) if k in used]
            if col_used:
                bottoms.append(cells[col_used[-1]])
        for ax in axes:
            ax.tick_params(labelbottom=ax in bottoms)
        if clock:
            fmt = mdates.DateFormatter("%H:%M:%S", tz=CENTRAL)
            axes[-1].xaxis.set_major_formatter(fmt)
            for ax in axes:
                ax.fmt_xdata = mdates.DateFormatter("%H:%M:%S.%f", tz=CENTRAL)
            first = datetime.fromtimestamp(t[0], timezone.utc).astimezone(CENTRAL)
            last_tz = central_tz_name(t[-1])
            tzs = first.strftime("%Z") + ("" if last_tz == first.strftime("%Z") else f"/{last_tz}")
            xlab = f"US Central time, {tzs}  ({first:%Y-%m-%d})"
        else:
            xlab = "seconds from start"
        for ax in bottoms:
            ax.set_xlabel(xlab, color=fg, fontsize=20)
        # as many time labels as fit the panel width at this font size (shared by all panels)
        if axes:
            width_px = self.fig.get_figwidth() * self.fig.dpi / cols
            nb = max(3, int(width_px / (120 if clock else 80)))
            if clock:
                axes[0].xaxis.set_major_locator(ClockLocator(nb))
                axes[0].xaxis.set_major_formatter(mdates.DateFormatter("%H:%M:%S", tz=CENTRAL))   # clock-aligned: CST offset is whole hours
            else:
                from matplotlib.ticker import MaxNLocator
                axes[0].xaxis.set_major_locator(MaxNLocator(nbins=nb))
        self.cursor_lines = []
        if self.cursor_t is not None:
            cx = self._to_x(self.cursor_t - t[0])
            self.cursor_lines = [ax.axvline(cx, color="#facc15", linewidth=1.3, alpha=0.9, zorder=6)
                                 for ax in axes]
        # value labels where the cursor crosses each line, and the cursor time at its bottom
        self.cursor_marks = []
        self.cursor_xtext = None
        if self.cursor_t is not None:
            for i, col in enumerate(self.selected):
                ax = axes[0 if one else i]
                color = self.color_of(col)
                dot, = ax.plot([], [], "o", color=color, markeredgecolor=bg, markeredgewidth=1.2,
                               markersize=6, zorder=7)
                ann = ax.annotate("", xy=(0, 0), xytext=(10, 8), textcoords="offset points", fontsize=12.5,
                                  fontweight="bold", color=color, zorder=12, annotation_clip=True,
                                  bbox=dict(boxstyle="round,pad=0.25", fc=bg, ec=color, lw=0.8, alpha=0.9))
                self.cursor_marks.append((ax, col, dot, ann))
            self.cursor_xtext = [ax.annotate(
                "", xy=(0, 0), xycoords=("data", "axes fraction"), xytext=(0, 3), textcoords="offset points",
                ha="center", va="bottom", fontsize=12, fontweight="bold", color="#0b1120", zorder=9,
                annotation_clip=True, bbox=dict(boxstyle="round,pad=0.3", fc="#facc15", ec="none"))
                for ax in bottoms]
            self._place_cursor_marks()
        if self.window:
            self.set_xlim_seconds(*self.window)
        axes[0].get_xlim()                       # settle autoscale now, so it doesn't fire on_xlim
        axes[0].callbacks.connect("xlim_changed", self.on_xlim)
        self.fig.tight_layout()
        self.canvas.draw_idle()


def main():
    ctk.set_appearance_mode("dark")
    root = ctk.CTk()
    root.title("INSPIRE AV Data Logger — data viewer")
    root.geometry("1500x950")
    root.minsize(1000, 650)
    root.after(400, lambda: root.attributes("-zoomed", True))    # open maximized (after CTk sets up the window)
    DataViewer(root, sys.argv[1] if len(sys.argv) > 1 else None).pack(fill="both", expand=True)
    root.mainloop()


if __name__ == "__main__":
    main()
