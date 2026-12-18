#!/usr/bin/env python3
"""Road-test data acquisition GUI.

One window to
  1. pick or create a run folder        ~/data_acquisition/data/<run>/
  2. drive: open the DBW road test (road_test.sh, tmux session "dbw"; shown in the Road test tab),
     start/stop the BEV cameras (run_bev.sh), record the rosbag into the run
  3. collect: import the LeafSpy log, download the comma route from comma connect
  4. process: ROS / LeafSpy / comma 20 Hz tables and the merge

    python3 ~/data_acquisition/code/gui/acquisition_gui.py      (or ./run_gui.sh)

Every job the GUI starts writes its output to <run>/logs/<job>_<time>.log and
runs in its own process session, so recording and the BEV keep running if this
window is closed. Recording/BEV started elsewhere are detected (pgrep) and can
be stopped here too.

Paths (environment overrides): DBW_DIR (~/Downloads/PS5_Serial),
BEV_SH (~/data_acquisition/code/CamBEV/run_bev.sh), DRIVE_DATA (~/data_acquisition/data),
DBW_SESSION (dbw).
"""
import datetime
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from tkinter import filedialog as _tk_filedialog

APP_NAME = "INSPIRE AV Data Logger"
ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")

try:
    import customtkinter as ctk
except ImportError:  # run with the GUI's venv: run_gui.sh
    raise SystemExit("customtkinter is missing. Start the GUI with run_gui.sh, or install it:\n"
                     "  python3 -m venv ~/data_acquisition/code/gui/.venv && "
                     "~/data_acquisition/code/gui/.venv/bin/pip install customtkinter")

HOME = os.path.expanduser("~")
CODE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_ROOT = os.path.expanduser(os.environ.get("DRIVE_DATA", "~/data_acquisition/data"))
DBW_DIR = os.path.expanduser(os.environ.get("DBW_DIR", "~/Downloads/PS5_Serial"))
ROUTE_EXPORT = os.path.join(DBW_DIR, "export_route_csv.py")   # Create profile: bag -> route CSV
MANUAL_PDF = os.path.join(CODE, "docs", "INSPIRE_AV_Data_Logger_Manual.pdf")   # "Manual" tab
BEV_SH = os.path.expanduser(os.environ.get("BEV_SH", "~/data_acquisition/code/CamBEV/run_bev.sh"))
SESSION = os.environ.get("DBW_SESSION", "dbw")
PID_STATE = os.environ.get("SPEED_PID_STATE", "/tmp/speed_pid_state.json")   # written by speed_pid.py, 2 Hz
BRIDGE_SOCK = os.environ.get("DBW_BRIDGE_SOCK", "/tmp/dbw_bridge.sock")        # dbw_gui_bridge.py (road_test.sh)
BRIDGE_STATE = os.environ.get("DBW_BRIDGE_STATE", "/tmp/dbw_bridge_state.json")
# Lateral control > GPS navigation routes: GPS desires CSVs for the comma 3X (comma/frogpilot_mods/README.md)
COMMA_HOST = os.environ.get("COMMA_HOST", "comma")                 # ssh host (alias in ~/.ssh/config)
GD_SCRIPT = os.path.join(CODE, "comma", "make_gps_desires.py")     # comma 20 Hz table -> GPS desires CSV
GD_DEVICE_PATHS = ("/data/gps_desires.csv",                        # the comma uses the first that exists
                   "/data/openpilot/selfdrive/modeld/gps_desires.csv",
                   "/data/openpilot/selfdrive/modeld/2-24.csv")
GD_DESTS = {"/data/gps_desires.csv  (used first, survives a reinstall)": GD_DEVICE_PATHS[0],
            "/data/openpilot/selfdrive/modeld/gps_desires.csv": GD_DEVICE_PATHS[1]}
GD_BACKUP_DIR = "/data/gps_desires_backup"                         # on the comma: replaced files go here


def comma_ssh(cmd, timeout=20):
    """Run a shell command on the comma -> (rc, output). rc 255 = ssh itself failed."""
    try:
        p = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", COMMA_HOST, cmd],
                           capture_output=True, text=True, timeout=timeout)
        return p.returncode, (p.stdout + p.stderr).strip()
    except (OSError, subprocess.TimeoutExpired) as e:
        return 255, str(e)


def gd_module():
    """comma/make_gps_desires.py (check_csv, describe, default_out), imported when first needed."""
    import importlib
    import sys as _sys
    d = os.path.dirname(GD_SCRIPT)
    if d not in _sys.path:
        _sys.path.insert(0, d)
    return importlib.import_module("make_gps_desires")


def bridge_send(cmd, timeout=5.0):
    """One console command to dbw_gui_bridge.py -> its reply line. OSError if it is not running."""
    import socket
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(timeout)
        s.connect(BRIDGE_SOCK)
        s.sendall(cmd.encode() + b"\n")
        data = b""
        while not data.endswith(b"\n"):
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
    return data.decode(errors="replace").strip()

RECORD_PATTERN = "ros2 bag record"
BEV_PATTERN = "bev_depth.multicam_infer"
N_RECORD_TOPICS = 24          # topics listed in record_bag.sh
RUN_NAME_RE = re.compile(r"^[A-Za-z0-9._-]+$")
ROUTE_RE = re.compile(r"^([0-9a-fA-F]{16}[/|])?[^/|\s]+--[^/|\s]+(/\d+(:\d+)?)?$")


# --------------------------------------------------------------------------- helpers
def sh(cmd, timeout=5):
    """Run a short command, return (rc, stdout)."""
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout
    except (OSError, subprocess.TimeoutExpired):
        return 1, ""


def pgrep(pattern):
    """PIDs of processes whose command line contains pattern (not this GUI, not shells)."""
    rc, out = sh(["pgrep", "-f", pattern])
    pids = []
    for tok in out.split():
        pid = int(tok)
        if pid == os.getpid():
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmd = f.read().replace(b"\0", b" ").decode(errors="replace")
        except OSError:
            continue
        if pattern in cmd and not cmd.startswith(("bash -c", "/bin/bash -c", "sh -c", "pgrep")):
            pids.append(pid)
    return pids


def du_mb(path):
    total = 0
    for root, _, files in os.walk(path):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return total / 1e6


def count_rows(path):
    try:
        with open(path, "rb") as f:
            return max(sum(1 for _ in f) - 1, 0)
    except OSError:
        return None


def stamp():
    return datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")


class Job:
    """A child process in its own session, output to a log file."""

    def __init__(self, name, cmd, log_path, cwd=None, env=None):
        self.name, self.cmd, self.log_path = name, cmd, log_path
        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.log = open(log_path, "ab", buffering=0)
        self.log.write(f"$ {' '.join(cmd)}\n".encode())
        self.proc = subprocess.Popen(cmd, stdout=self.log, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, cwd=cwd,
                                     env={**os.environ, **(env or {})}, start_new_session=True)
        self.started = time.time()
        self.pos = 0

    @property
    def pid(self):
        return self.proc.pid

    def running(self):
        return self.proc.poll() is None

    def signal(self, sig):
        try:
            os.killpg(self.proc.pid, sig)
        except ProcessLookupError:
            pass

    def new_output(self):
        try:
            with open(self.log_path, "rb") as f:
                f.seek(self.pos)
                data = f.read()
                self.pos += len(data)
            return data.decode(errors="replace")
        except OSError:
            return ""


# --------------------------------------------------------------------------- look
ctk.set_appearance_mode("dark")
ctk.set_default_color_theme("blue")

# (light, dark) colour pairs
C = {
    "bg": ("#eef2f7", "#0b1120"), "card": ("#ffffff", "#131c2e"), "tile": ("#f6f8fb", "#1a2438"),
    "border": ("#dbe3ec", "#22304a"), "text": ("#0f172a", "#e2e8f0"), "muted": ("#64748b", "#8b9bb4"),
    "header": ("#0f172a", "#060b16"), "accent": ("#2563eb", "#3b82f6"), "accent_hi": ("#1d4ed8", "#2563eb"),
    "danger": ("#dc2626", "#e11d48"), "danger_hi": ("#b91c1c", "#be123c"),
    "soft": ("#e2e8f0", "#24324d"), "soft_hi": ("#cbd5e1", "#2e3f60"),
    "console": ("#0b1220", "#070c18"), "console_fg": "#cbd5e1",
}
PILL = {  # state -> (background, text) as (light, dark) pairs
    "idle": (("#f1f5f9", "#1e293b"), ("#64748b", "#94a3b8")),
    "ok": (("#dcfce7", "#0f2f22"), ("#166534", "#4ade80")),
    "busy": (("#dbeafe", "#14254a"), ("#1e40af", "#7cb2ff")),
    "rec": (("#fee2e2", "#3b1220"), ("#b91c1c", "#fb7185")),
    "warn": (("#fef3c7", "#33270b"), ("#92400e", "#fbbf24")),
    "fail": (("#fee2e2", "#3b1220"), ("#b91c1c", "#fb7185")),
}
BADGE = {"done": (("#dcfce7", "#0f2f22"), ("#166534", "#4ade80")),
         "raw": (("#fef3c7", "#33270b"), ("#92400e", "#fbbf24")),
         "none": (("#eef2f7", "#1e293b"), ("#94a3b8", "#64748b"))}
JOB_COLORS = ["#38bdf8", "#a78bfa", "#f472b6", "#34d399", "#fbbf24", "#60a5fa", "#fb923c"]


def pick_font(*names):
    import tkinter.font as tkfont
    have = set(tkfont.families())
    return next((n for n in names if n in have), "TkDefaultFont")


# ------------------------------------------------------------------ dialogs (modern look)
_NO_DEFAULT = object()


def _dialog(title, text, buttons, kind="info", entry=None, enter=_NO_DEFAULT):
    """Modal dialog. buttons: [(label, value, style)], first 'primary'/'danger' is the Enter default,
    the last button is the Esc/close value. Returns the chosen value (or entry text)."""
    root = tk._default_root
    F = pick_font("Ubuntu", "Noto Sans", "DejaVu Sans")
    win = ctk.CTkToplevel(root)
    win.title(title)
    win.resizable(False, False)
    win.configure(fg_color=C["card"])
    if root is not None:
        win.transient(root)
    result = {"v": buttons[-1][1]}
    icon_txt, icon_col = {"info": ("i", C["accent"]), "warning": ("!", ("#d97706", "#f59e0b")),
                          "error": ("✕", C["danger"]), "question": ("?", C["accent"])}.get(kind, ("i", C["accent"]))
    body = ctk.CTkFrame(win, fg_color="transparent")
    body.pack(fill="both", expand=True, padx=22, pady=(20, 12))
    ctk.CTkLabel(body, text=icon_txt, width=40, height=40, corner_radius=20, fg_color=icon_col,
                 text_color="white", font=ctk.CTkFont(F, 18, "bold")).grid(row=0, column=0, rowspan=2, sticky="n", padx=(0, 14))
    ctk.CTkLabel(body, text=title, font=ctk.CTkFont(F, 15, "bold"), text_color=C["text"],
                 anchor="w").grid(row=0, column=1, sticky="w")
    ctk.CTkLabel(body, text=text, font=ctk.CTkFont(F, 12), text_color=C["muted"], justify="left",
                 anchor="w", wraplength=460).grid(row=1, column=1, sticky="w", pady=(4, 0))
    ent = None
    if entry is not None:
        ent = ctk.CTkEntry(body, width=420, height=36, font=ctk.CTkFont(F, 13))
        ent.insert(0, entry)
        ent.grid(row=2, column=1, sticky="w", pady=(12, 0))
    bar = ctk.CTkFrame(win, fg_color="transparent")
    bar.pack(fill="x", padx=22, pady=(4, 18))

    def choose(v):
        result["v"] = (ent.get() if (ent is not None and v is True) else v)
        win.grab_release()
        win.destroy()
    default = None
    for label, value, style in reversed(buttons):
        fg, hov, tc = {"primary": (C["accent"], C["accent_hi"], "white"),
                       "danger": (C["danger"], C["danger_hi"], "white")}.get(style, (C["soft"], C["soft_hi"], C["text"]))
        ctk.CTkButton(bar, text=label, width=110, height=36, corner_radius=8, fg_color=fg, hover_color=hov,
                      text_color=tc, font=ctk.CTkFont(F, 13, "bold" if style != "soft" else "normal"),
                      command=lambda v=value: choose(v)).pack(side="right", padx=(8, 0))
        if style in ("primary", "danger"):
            default = value
    if enter is not _NO_DEFAULT:
        default = enter
    win.bind("<Return>", lambda e: choose(default if default is not None else buttons[0][1]))
    win.bind("<Escape>", lambda e: choose(buttons[-1][1]))
    win.protocol("WM_DELETE_WINDOW", lambda: choose(buttons[-1][1]))
    win.update_idletasks()
    if root is not None:
        x = root.winfo_rootx() + (root.winfo_width() - win.winfo_reqwidth()) // 2
        y = root.winfo_rooty() + (root.winfo_height() - win.winfo_reqheight()) // 3
        win.geometry(f"+{max(x, 0)}+{max(y, 0)}")
    try:
        win.wait_visibility()
        win.grab_set()
    except tk.TclError:
        pass
    (ent or win).focus_force()
    win.wait_window()
    return result["v"]


class _MessageBox:
    def showinfo(self, title, message="", **k):
        _dialog(title, message, [("OK", None, "primary")], "info")

    def showwarning(self, title, message="", **k):
        _dialog(title, message, [("OK", None, "primary")], "warning")

    def showerror(self, title, message="", **k):
        _dialog(title, message, [("OK", None, "primary")], "error")

    def askyesno(self, title, message="", icon="question", default="yes", **k):
        danger = icon == "warning"
        # warnings (e.g. closing the DBW session): Enter = No, so a stray Enter can't confirm
        return bool(_dialog(title, message, [("Yes", True, "danger" if danger else "primary"), ("No", False, "soft")],
                            "warning" if danger else "question",
                            enter=False if (danger or default == "no") else _NO_DEFAULT))

    def askyesnocancel(self, title, message="", **k):
        return _dialog(title, message, [("Yes", True, "primary"), ("No", False, "soft"), ("Cancel", None, "soft")],
                       "question")


class _SimpleDialog:
    def askstring(self, title, prompt, initialvalue="", **k):
        v = _dialog(title, prompt, [("Create", True, "primary"), ("Cancel", None, "soft")], "question",
                    entry=initialvalue or "")
        return v if isinstance(v, str) else None


class _FileDialog:
    def askopenfilename(self, title="Open", initialdir=None, filetypes=None, **k):
        """GNOME's own file chooser (zenity) when available, else Tk's."""
        if shutil.which("zenity"):
            cmd = ["zenity", "--file-selection", f"--title={title}"]
            if initialdir:
                cmd.append(f"--filename={initialdir.rstrip('/')}/")
            for name, pat in filetypes or []:
                cmd.append(f"--file-filter={name} | {pat}")
            p = subprocess.run(cmd, capture_output=True, text=True)
            return p.stdout.strip() if p.returncode == 0 else ""
        return _tk_filedialog.askopenfilename(title=title, initialdir=initialdir, filetypes=filetypes or [])

    def askdirectory(self, title="Folder", initialdir=None, **k):
        if shutil.which("zenity"):
            cmd = ["zenity", "--file-selection", "--directory", f"--title={title}"]
            if initialdir:
                cmd.append(f"--filename={initialdir.rstrip('/')}/")
            p = subprocess.run(cmd, capture_output=True, text=True)
            return p.stdout.strip() if p.returncode == 0 else ""
        return _tk_filedialog.askdirectory(title=title, initialdir=initialdir)


messagebox, simpledialog, filedialog = _MessageBox(), _SimpleDialog(), _FileDialog()


class App:
    def __init__(self, root):
        self.root = root
        root.title(APP_NAME)
        try:                                     # window / taskbar icon
            self._icons = [tk.PhotoImage(file=os.path.join(ASSETS, f"icon_{n}.png")) for n in (256, 64, 48)]
            root.iconphoto(True, *self._icons)
        except tk.TclError:
            pass
        root.geometry("1600x1100")
        root.minsize(1150, 820)
        root.after(50, self._maximize)
        root.configure(fg_color=C["bg"])
        self.jobs = []            # every Job started here (log tailing)
        self.record_job = None
        self.bev_job = None
        self.proc_queue = []      # pending processing steps
        self.proc_job = None
        self.proc_failed = False
        self.job_tags = {}
        os.makedirs(DATA_ROOT, exist_ok=True)

        self.F = pick_font("Ubuntu", "Noto Sans", "DejaVu Sans")
        self.MONO = pick_font("Ubuntu Mono", "DejaVu Sans Mono", "Noto Mono")

        self._build_header(root)
        page = ctk.CTkFrame(root, fg_color="transparent")
        page.pack(fill="both", expand=True, padx=18, pady=(8, 16))
        self.collect_page = page
        body = ctk.CTkFrame(page, fg_color="transparent")
        body.pack(fill="both", expand=True)
        self.x11 = None           # X connection for the BEV view (x11embed.py), opened when first needed
        self.bev_win = None       # the BEV's OpenCV window while it is inside the GUI (Road test > BEV view)
        self.road_starting = 0    # time road_test.sh start was launched from the Road test tab
        self.bridge_seq = 0       # last gui-bridge event shown in the message log
        self.pane_seen = {}       # pane -> last warning line logged
        self.sub_pages = {"controls": body, "road": self._build_road_page(page)}
        self.subtab = "controls"
        self.subtabs.set(self.subtab_names["controls"])
        self.viewer = None        # "View data" tab, built the first time it is opened
        self.viewer_run = None    # run the viewer was last pointed at from here
        body.columnconfigure(0, weight=3, uniform="col")
        body.columnconfigure(1, weight=2, uniform="col")
        body.rowconfigure(4, weight=1)
        self._build_run(self.card(body, "1", "Run folder", "~/data_acquisition/data/<run>",
                                  row=0, column=0, columnspan=2))
        # Drive: its own row, one line (title + the button that opens the Road test sub-tab)
        self._build_drive(self.card(body, "2", "Drive", "", row=1, column=0, columnspan=2))
        self._build_collect(self.card(body, "3", "Data download", "LeafSpy · comma connect", row=2, column=0, columnspan=2))
        self._build_process(self.card(body, "4", "Process", "20 Hz tables and merge",
                                      row=3, column=0, columnspan=2))
        self._build_log(self.card(body, "", "Log", "job output · saved in <run>/logs/",
                                  row=4, column=0, columnspan=2))

        self.refresh_runs(select_newest=True)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.bind_all("<F12>", self.disengage)    # F12 anywhere in the GUI = DISENGAGE (as in the tmux session)
        self.tick()

    # ------------------------------------------------------------------ helpers
    def _maximize(self):
        try:
            self.root.attributes("-zoomed", True)
        except tk.TclError:
            pass

    def font(self, size=13, bold=False, mono=False):
        return ctk.CTkFont(self.MONO if mono else self.F, size, "bold" if bold else "normal")

    def button(self, parent, text, command, style="soft", width=0, height=36, size=13):
        fg, hov, tc = {"primary": (C["accent"], C["accent_hi"], "white"),
                       "danger": (C["danger"], C["danger_hi"], "white")}.get(style, (C["soft"], C["soft_hi"], C["text"]))
        return ctk.CTkButton(parent, text=text, command=command, fg_color=fg, hover_color=hov, text_color=tc,
                             corner_radius=10, height=height, width=width or 120,
                             font=self.font(size, bold=style != "soft"))

    def _build_header(self, root):
        h = ctk.CTkFrame(root, fg_color=C["header"], corner_radius=0, height=80)
        h.pack(fill="x")
        h.pack_propagate(False)
        self.header = h
        try:                                     # INSPIRE logo on a light tile (it is grey/orange)
            from PIL import Image
            img = Image.open(os.path.join(ASSETS, "logo.png"))
            hgt = 50
            logo_img = ctk.CTkImage(img, size=(round(img.width * hgt / img.height), hgt))
            tile = ctk.CTkFrame(h, fg_color="#f8fafc", corner_radius=12)
            tile.pack(side="left", padx=(20, 14), pady=10)
            ctk.CTkLabel(tile, image=logo_img, text="").pack(padx=10, pady=4)
        except Exception:
            ctk.CTkLabel(h, text="◆", width=42, height=42, corner_radius=12, fg_color="#2563eb",
                         text_color="white", font=self.font(20, True)).pack(side="left", padx=(20, 12), pady=15)
        box = ctk.CTkFrame(h, fg_color="transparent")
        box.pack(side="left")
        ctk.CTkLabel(box, text=APP_NAME, text_color="white",
                     font=self.font(20, True)).pack(anchor="w")
        ctk.CTkLabel(box, text="Nissan Leaf DBW  ·  BEV cameras  ·  ROS  ·  comma  ·  LeafSpy",
                     text_color="#94a3b8", font=self.font(11)).pack(anchor="w")
        # Main tabs: three separate buttons with space between them. The Collect data sub-tabs
        # (Data control / Road test) sit right after Collect data, joined to it by a blue line, and are
        # hidden on View data. Manual is not a page (it opens the PDF), so it is never shown selected.
        tab_blue = "#2563eb"
        bar = ctk.CTkFrame(h, fg_color="transparent")
        bar.pack(side="left", padx=(36, 0))
        self.tab_btns = {}
        for name in ("Collect data", "View data", "Manual"):
            b = ctk.CTkButton(bar, text=name, font=self.font(14, True), height=42, width=120, corner_radius=12,
                              fg_color="#1e293b", hover_color="#334155", text_color="white",
                              command=lambda n=name: self.show_tab(n))
            b.pack(side="left", padx=(0 if name == "Collect data" else 18, 0))
            self.tab_btns[name] = b
            if name == "Collect data":
                self.subwrap = ctk.CTkFrame(bar, fg_color="transparent")
                self.subwrap.pack(side="left")
                ctk.CTkFrame(self.subwrap, fg_color=tab_blue, corner_radius=0, width=14, height=3).pack(side="left")
                self.subtab_names = {"controls": "Data control", "road": "Road test"}
                self.subtabs = ctk.CTkSegmentedButton(
                    self.subwrap, values=list(self.subtab_names.values()), font=self.font(13, True), height=34,
                    corner_radius=10, fg_color=tab_blue, unselected_color="#1e293b",
                    unselected_hover_color="#334155", selected_color=tab_blue, selected_hover_color="#1d4ed8",
                    text_color="white",
                    command=lambda v: self.show_subtab(next(k for k, n in self.subtab_names.items() if n == v)))
                self.subtabs.pack(side="left")
        self.cur_tab = "Collect data"
        self.mark_tab("Collect data")
        self.theme_switch = ctk.CTkSwitch(h, text="Dark", font=self.font(12), text_color="#cbd5e1",
                                          command=self.toggle_theme, progress_color="#3b82f6")
        self.theme_switch.select()
        self.theme_switch.pack(side="right", padx=(10, 22))
        self.clock = ctk.CTkLabel(h, text="", text_color="#cbd5e1", font=self.font(14))
        self.clock.pack(side="right", padx=18)

    def mark_tab(self, name):
        """Show which main tab is open (blue) in the header."""
        for n, b in self.tab_btns.items():
            b.configure(fg_color="#2563eb" if n == name else "#1e293b",
                        hover_color="#1d4ed8" if n == name else "#334155")

    def toggle_theme(self):
        ctk.set_appearance_mode("dark" if self.theme_switch.get() else "light")

    def card(self, parent, num, title, subtitle, row, column, columnspan=1):
        outer = ctk.CTkFrame(parent, fg_color=C["card"], corner_radius=16, border_width=1,
                             border_color=C["border"])
        outer.grid(row=row, column=column, columnspan=columnspan, sticky="nsew",
                   padx=(0 if column == 0 else 7, 0 if column + columnspan >= 2 else 7), pady=7)
        top = ctk.CTkFrame(outer, fg_color="transparent")
        top.pack(fill="x", padx=18, pady=(12, 2))
        if num:
            ctk.CTkLabel(top, text=num, width=26, height=26, corner_radius=13, fg_color=C["accent"],
                         text_color="white", font=self.font(12, True)).pack(side="left", padx=(0, 10))
        ctk.CTkLabel(top, text=title, text_color=C["text"], font=self.font(16, True)).pack(side="left")
        ctk.CTkLabel(top, text=subtitle, text_color=C["muted"], font=self.font(11)).pack(side="left", padx=12)
        inner = ctk.CTkFrame(outer, fg_color="transparent")
        inner.pack(fill="both", expand=True, padx=18, pady=(6, 14))
        return inner

    def pill(self, parent, width=300):
        return ctk.CTkLabel(parent, text="", width=width, height=30, corner_radius=15, anchor="w",
                            font=self.font(12, True))

    def set_pill(self, label, state, text):
        bg, fg = PILL[state]
        new = "   ● " + text
        if label.cget("text") != new or label.cget("fg_color") != bg:
            label.configure(text=new, fg_color=bg, text_color=fg)

    def lbl(self, parent, text, muted=False, bold=False, size=13):
        return ctk.CTkLabel(parent, text=text, text_color=C["muted"] if muted else C["text"],
                            font=self.font(size, bold))

    # ------------------------------------------------------------------ layout
    def _build_run(self, f):
        bar = ctk.CTkFrame(f, fg_color="transparent")
        bar.pack(fill="x")
        self.run_var = tk.StringVar()
        self.run_combo = ctk.CTkComboBox(bar, variable=self.run_var, width=380, height=38, state="readonly",
                                         corner_radius=10, border_color=C["border"], button_color=C["soft"],
                                         button_hover_color=C["soft_hi"], font=self.font(14),
                                         dropdown_font=self.font(13),
                                         command=lambda v: self.update_run_status())
        self.run_combo.pack(side="left")
        self.button(bar, "＋  New run", self.new_run, "primary", height=38).pack(side="left", padx=(12, 6))
        self.button(bar, "Open folder", self.open_run_folder, height=38).pack(side="left", padx=6)
        self.button(bar, "⟳  Refresh", lambda: self.refresh_runs(), height=38).pack(side="left", padx=6)
        tiles = ctk.CTkFrame(f, fg_color="transparent")
        tiles.pack(fill="x", pady=(14, 0))
        self.tiles = {}
        for i, (key, name, icon) in enumerate((("ros", "ROS", "⬢"), ("leafspy", "LeafSpy", "⚡"),
                                               ("comma", "comma", "◉"), ("merged", "Merged", "⧉"))):
            t = ctk.CTkFrame(tiles, fg_color=C["tile"], corner_radius=12, border_width=1, border_color=C["border"])
            t.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else 10, 0))
            tiles.columnconfigure(i, weight=1, uniform="tile")
            head = ctk.CTkFrame(t, fg_color="transparent")
            head.pack(fill="x", padx=14, pady=(12, 2))
            ctk.CTkLabel(head, text=f"{icon}  {name}", text_color=C["text"], font=self.font(14, True)).pack(side="left")
            badge = ctk.CTkLabel(head, text="", height=22, corner_radius=11, font=self.font(11, True))
            badge.pack(side="right")
            detail = ctk.CTkLabel(t, text="", text_color=C["muted"], font=self.font(12), justify="left",
                                  anchor="w", wraplength=260)
            detail.pack(fill="x", padx=14, pady=(0, 12))
            self.tiles[key] = (badge, detail)

    def _build_drive(self, f):
        """Drive card: everything for driving is on the Road test sub-tab; this only takes you there."""
        self.bev_only = tk.BooleanVar(value=False)     # BEV_OPTS for road_test.sh (full BEV window)
        top = f.master.winfo_children()[0]              # the card's title line: the button goes next to the title
        top.pack_configure(pady=12)
        f.pack_forget()                                 # no body: the card is one line high
        self.button(top, "road_test", lambda: self.show_subtab("road"), "primary", width=150, height=34,
                    size=14).pack(side="left", padx=(8, 0))
        self.lbl(top, "everything for the drive: start/stop, ROS bag, engage, control modes, BEV",
                 muted=True, size=12).pack(side="left", padx=14)

    def _build_collect(self, f):
        self.lbl(f, "LeafSpy log", bold=True).grid(row=0, column=0, sticky="w")
        ls_row = ctk.CTkFrame(f, fg_color="transparent")
        ls_row.grid(row=1, column=0, sticky="w", pady=(6, 16))
        self.button(ls_row, "⬇  Latest from Downloads", self.import_latest_leafspy, "primary",
                    width=210).pack(side="left")
        self.button(ls_row, "Choose CSV…", self.import_leafspy, width=130).pack(side="left", padx=(8, 0))
        self.lbl(f, "comma route ID", bold=True).grid(row=2, column=0, sticky="w")
        self.route_var = tk.StringVar()
        ctk.CTkEntry(f, textvariable=self.route_var, height=38, corner_radius=10, border_color=C["border"],
                     font=self.font(13, mono=True)).grid(row=3, column=0, sticky="ew", pady=(6, 2))
        self.lbl(f, "e.g. 2d316dc7e5754b05/00000003--abd4d49a2a   (+ /1 or /1:3)", muted=True,
                 size=11).grid(row=4, column=0, sticky="w")
        row = ctk.CTkFrame(f, fg_color="transparent")
        row.grid(row=5, column=0, sticky="w", pady=(10, 0))
        self.button(row, "⬇  Download from comma connect", self.fetch_comma, "primary", width=250).pack(side="left")
        self.driver_cam = tk.BooleanVar(value=True)
        ctk.CTkSwitch(row, text="driver camera", variable=self.driver_cam, font=self.font(12),
                      text_color=C["text"]).pack(side="left", padx=14)
        f.columnconfigure(0, weight=1)

    def _build_process(self, f):
        self.do = {k: tk.BooleanVar(value=True) for k in ("ros", "leafspy", "comma", "merge")}
        labels = {"ros": "ROS 20 Hz  (bag replay)", "leafspy": "LeafSpy 20 Hz",
                  "comma": "comma 20 Hz", "merge": "Merge"}
        steps = ctk.CTkFrame(f, fg_color="transparent")
        steps.grid(row=0, column=0, sticky="w")
        for i, k in enumerate(self.do):
            if i:
                self.lbl(steps, "→", muted=True, size=15).pack(side="left", padx=10)
            ctk.CTkCheckBox(steps, text=labels[k], variable=self.do[k], font=self.font(13), corner_radius=6,
                            text_color=C["text"], checkbox_width=22, checkbox_height=22).pack(side="left")
        btns = ctk.CTkFrame(f, fg_color="transparent")
        btns.grid(row=0, column=1, sticky="e")
        self.button(btns, "▶  Run selected", self.start_processing, "primary", width=160, height=40).pack(side="left", padx=4)
        self.button(btns, "■  Stop", self.stop_processing, width=100, height=40).pack(side="left", padx=4)
        stat = ctk.CTkFrame(f, fg_color="transparent")
        stat.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(14, 0))
        self.proc_status = self.pill(stat, width=560)
        self.proc_status.pack(side="left")
        self.progress = ctk.CTkProgressBar(stat, mode="determinate", height=8, corner_radius=4,
                                           progress_color=C["accent"], fg_color=C["soft"])
        self.progress.pack(side="left", fill="x", expand=True, padx=(16, 0))
        self.progress.set(0)
        self.set_pill(self.proc_status, "idle", "idle")
        f.columnconfigure(0, weight=1)

    def _build_log(self, f):
        self.log = ctk.CTkTextbox(f, height=180, font=self.font(13, mono=True), wrap="none",
                                  fg_color=C["console"], text_color=C["console_fg"], corner_radius=12,
                                  border_width=0, scrollbar_button_color="#334155",
                                  scrollbar_button_hover_color="#475569")
        self.log.pack(fill="both", expand=True)
        self.log.tag_config("time", foreground="#475569")
        self.log.tag_config("err", foreground="#f87171")
        self.log.tag_config("good", foreground="#4ade80")
        self.log.tag_config("warn", foreground="#fbbf24")
        self.log.tag_config("gui", foreground="#e2e8f0")
        self.log.configure(state="disabled")

    # ------------------------------------------------------------------ run folder
    def run_path(self, need=True):
        name = self.run_var.get()
        if not name:
            if need:
                messagebox.showwarning("No run", "Create or pick a run folder first.")
            return None
        return os.path.join(DATA_ROOT, name)

    def refresh_runs(self, select_newest=False, select=None):
        runs = sorted((d for d in os.listdir(DATA_ROOT) if os.path.isdir(os.path.join(DATA_ROOT, d))),
                      reverse=True)
        self.run_combo.configure(values=runs or [""])
        if select:
            self.run_var.set(select)
        elif (select_newest or self.run_var.get() not in runs) and runs:
            self.run_var.set(runs[0])
        self.update_run_status()

    def new_run(self):
        name = simpledialog.askstring(
            "New run", "Run folder name (letters, digits, . _ -):",
            initialvalue=datetime.datetime.now().strftime("%Y-%m-%d_%H-%M") + "_road_test", parent=self.root)
        if not name:
            return
        name = name.strip()
        if not RUN_NAME_RE.match(name):
            messagebox.showerror("Bad name", "Use only letters, digits, '.', '_' and '-'.")
            return
        path = os.path.join(DATA_ROOT, name)
        if os.path.exists(path):
            messagebox.showinfo("Exists", f"{name} already exists; selected it.")
        for sub in ("comma/realdata", "leafspy", "ros", "logs"):
            os.makedirs(os.path.join(path, sub), exist_ok=True)
        self.refresh_runs(select=name)
        self.say(f"run folder: {path}")

    def show_tab(self, name):
        """Switch the window between the Collect data page and the data viewer.

        The viewer (and matplotlib) is loaded the first time its tab is opened. When the run picked
        on the Collect data page has changed since then, the viewer switches to it.
        "Manual" is not a page: it opens the user manual PDF in the PDF viewer and keeps the page."""
        if name == "Manual":
            self.mark_tab(self.cur_tab)
            self.open_manual()
            return
        self.cur_tab = name
        self.mark_tab(name)
        if name == "View data":
            run = self.run_var.get() or None
            if self.viewer is None:
                try:
                    import sys as _sys
                    _sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
                    import data_viewer
                except ImportError as e:
                    self.mark_tab("Collect data")
                    self.cur_tab = "Collect data"
                    messagebox.showerror("Data viewer", f"cannot load the viewer ({e}). Install its packages:\n"
                                         "~/data_acquisition/code/gui/.venv/bin/pip install matplotlib pandas")
                    return
                self.viewer = data_viewer.DataViewer(self.root, run)
            elif run != self.viewer_run:
                self.viewer.set_runs(run)
            self.viewer_run = run
            self.collect_page.pack_forget()
            self.subwrap.pack_forget()
            self.viewer.pack(fill="both", expand=True)
        else:
            if self.viewer is not None:
                self.viewer.stop_play()
                self.viewer.pack_forget()
            self.subwrap.pack(side="left", after=self.tab_btns["Collect data"])
            self.collect_page.pack(fill="both", expand=True, padx=18, pady=(8, 16))

    def open_manual(self):
        if not os.path.isfile(MANUAL_PDF):
            messagebox.showerror("Manual", f"The manual is missing:\n{MANUAL_PDF}\n\n"
                                 "Rebuild it with docs/manual_src (see its README.md).")
            return
        try:
            subprocess.Popen(["xdg-open", MANUAL_PDF], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL, start_new_session=True)
        except OSError as e:
            messagebox.showerror("Manual", f"Cannot open the manual ({e}):\n{MANUAL_PDF}")
            return
        self.say(f"opening the manual: {MANUAL_PDF}")

    def open_run_folder(self):
        path = self.run_path()
        if path:
            subprocess.Popen(["xdg-open", path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def update_run_status(self):
        path = self.run_path(need=False)

        def tile(key, state, badge, detail):
            bg, fg = BADGE[state]
            b, d = self.tiles[key]
            b.configure(text=f"  {badge}  ", fg_color=bg, text_color=fg)
            d.configure(text=detail)
        if not path or not os.path.isdir(path):
            for k in self.tiles:
                tile(k, "none", "—", "no run selected")
            return

        def rows(p):
            n = count_rows(p)
            return f"{n:,} rows" if n is not None else "?"
        bags = sorted(glob.glob(os.path.join(path, "ros", "rosbag2_*")))
        r20 = os.path.join(path, "ros", "ros_data_20hz.csv")
        bag_txt = ("\n".join(f"{os.path.basename(b)[8:]}  {du_mb(b):.0f} MB" for b in bags) or "no bag yet")
        if os.path.exists(r20):
            tile("ros", "done", "20 Hz ✓", f"{rows(r20)}\n{bag_txt}")
        else:
            tile("ros", "raw" if bags else "none", "bag" if bags else "empty", bag_txt)
        raw = [p for p in glob.glob(os.path.join(path, "leafspy", "*.csv")) if not p.endswith("hz.csv")]
        l20 = glob.glob(os.path.join(path, "leafspy", "*_20hz.csv"))
        raw_txt = "\n".join(os.path.basename(p) for p in raw) or "no log imported"
        if l20:
            tile("leafspy", "done", "20 Hz ✓", f"{rows(l20[0])}\n{raw_txt}")
        else:
            tile("leafspy", "raw" if raw else "none", "log" if raw else "empty", raw_txt)
        segs = sorted(os.path.basename(p) for p in glob.glob(os.path.join(path, "comma", "realdata", "*--*--*")))
        c20 = glob.glob(os.path.join(path, "comma", "*_export", "comma_data_20hz_*.csv"))
        seg_txt = (f"{len(segs)} segment(s): " + ", ".join(s.rsplit("--", 1)[-1] for s in segs)
                   + f"\n{segs[0].rsplit('--', 1)[0]}") if segs else "no segments downloaded"
        if c20:
            tile("comma", "done", "20 Hz ✓", f"{rows(c20[0])}\n{seg_txt}")
        else:
            tile("comma", "raw" if segs else "none", "raw" if segs else "empty", seg_txt)
        m = os.path.join(path, "merged_data_20hz.csv")
        if os.path.exists(m):
            when = datetime.datetime.fromtimestamp(os.path.getmtime(m)).strftime("%Y-%m-%d %H:%M")
            tile("merged", "done", "✓", f"{rows(m)}\nmerged_data_20hz.csv\n{when}")
        else:
            tile("merged", "none", "—", "not merged yet")

    # ------------------------------------------------------------------ jobs / log
    def say(self, text):
        text = text.rstrip("\n")
        m = re.match(r"^\[([A-Za-z0-9_]+)\] ?(.*)$", text)
        job, body = (m.group(1), m.group(2)) if m else (None, text)
        low = body.lower()
        tag = ("err" if re.search(r"error|failed|traceback|refus|not found|cannot", low) else
               "good" if re.search(r"finished ok|^wrote |done\b|^done", low) else
               "warn" if "warn" in low or "stopped (signal" in low else "gui" if not job else None)
        self.log.configure(state="normal")
        self.log.insert("end", datetime.datetime.now().strftime("%H:%M:%S  "), "time")
        if job:
            if job not in self.job_tags:
                self.job_tags[job] = f"job_{job}"
                self.log.tag_config(self.job_tags[job], foreground=JOB_COLORS[len(self.job_tags) % len(JOB_COLORS)])
            self.log.insert("end", f"{job:<15.15}", self.job_tags[job])
        self.log.insert("end", body + "\n", tag or ())
        if float(self.log.index("end")) > 5000:
            self.log.delete("1.0", "1000.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def start_job(self, name, cmd, cwd=None, env=None, run=None):
        run = run or self.run_path(need=False) or DATA_ROOT
        log_path = os.path.join(run, "logs", f"{name}_{stamp()}.log")
        try:
            job = Job(name, cmd, log_path, cwd=cwd, env=env)
        except OSError as e:
            messagebox.showerror(name, f"could not start: {e}")
            return None
        self.jobs.append(job)
        self.say(f"[{name}] started (pid {job.pid}), log: {log_path}")
        return job

    def tail_jobs(self):
        for job in list(self.jobs):
            out = job.new_output()
            if out:
                for line in out.splitlines():
                    if line.strip():
                        self.say(f"[{job.name}] {line}")
            if not job.running() and not getattr(job, "reported", False):
                out = job.new_output()
                for line in out.splitlines():
                    if line.strip():
                        self.say(f"[{job.name}] {line}")
                job.reported = True
                rc = job.proc.returncode
                self.say(f"[{job.name}] " + ("finished OK" if rc == 0 else
                                             f"stopped (signal {-rc})" if rc < 0 else f"FAILED, exit code {rc}"))
                self.jobs.remove(job)

    # ------------------------------------------------------------------ Collect data sub-tabs
    def show_subtab(self, key):
        """Data control / Road test pages of the Collect data tab."""
        self.subtabs.set(self.subtab_names[key])
        if key == self.subtab:
            return
        self.sub_pages[self.subtab].pack_forget()
        self.sub_pages[key].pack(fill="both", expand=True)
        self.subtab = key
        self.root.update_idletasks()
        if key == "road":
            self.road_tick(self.dbw_running())

    def get_x11(self):
        if self.x11 is None:
            try:
                import sys as _sys
                _sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
                import x11embed
                self.x11 = x11embed.X11()
            except Exception as e:  # no python-xlib / no X display
                self.say(f"cannot show other windows in the GUI ({e}); "
                         "install: ~/data_acquisition/code/gui/.venv/bin/pip install python-xlib")
                self.x11 = False
        return self.x11 or None

    def block_title(self, parent, text, **pack):
        """Title at the top of a block (Road test tab). Ubuntu is a variable font and Tk can't pick its
        bold weight (it renders almost regular), so titles use DejaVu Sans, which has a real bold file."""
        if not hasattr(self, "title_font"):
            fam = "DejaVu Sans" if "DejaVu Sans" in tkfont.families(self.root) else self.F
            self.title_font = ctk.CTkFont(fam, 14, "bold")
        lab = ctk.CTkLabel(parent, text=text, text_color=C["text"], font=self.title_font, anchor="w")
        lab.pack(**(pack or dict(fill="x", padx=14, pady=(10, 2))))
        return lab

    def _page(self, parent):
        pg = ctk.CTkFrame(parent, fg_color=C["card"], corner_radius=16, border_width=1, border_color=C["border"])
        bar = ctk.CTkFrame(pg, fg_color="transparent")
        bar.pack(fill="x", padx=16, pady=(12, 10))
        return pg, bar

    def _build_road_page(self, parent):
        pg = ctk.CTkFrame(parent, fg_color=C["card"], corner_radius=16, border_width=1, border_color=C["border"])
        ctl = ctk.CTkFrame(pg, fg_color=C["tile"], corner_radius=12, border_width=1, border_color=C["border"])
        ctl.pack(fill="x", padx=16, pady=(12, 10))
        self.block_title(ctl, "Road test control")
        bar = ctk.CTkFrame(ctl, fg_color="transparent")
        bar.pack(fill="x", padx=14, pady=(4, 10))
        # buttons on the left (in this order), session status on the right
        # Stop asks first (closes the whole dbw session)
        self.button(bar, "▶  Start road test", self.start_road_test, "primary", width=170).pack(side="left", padx=(0, 4))
        self.button(bar, "■  Stop road test", self.close_road_test, width=160).pack(side="left", padx=4)
        self.button(bar, "Terminal view (debug)", self.open_road_test, width=180).pack(side="left", padx=4)
        self.button(bar, "⏻  DISENGAGE  (F12)", self.disengage, "danger", width=200).pack(side="left", padx=(4, 0))
        self.road_pill = self.pill(bar, width=420)
        self.road_pill.pack(side="right")
        self._build_drive_ctrl(pg)
        self._build_monitor(pg)
        return pg

    # Speed control panel (Road test tab): talks to speed_pid through the commands pane and runs
    # route_speed.py in the route_speed pane, so every action also shows in those panes.
    def _build_drive_ctrl(self, pg):
        box = ctk.CTkFrame(pg, fg_color=C["tile"], corner_radius=12, border_width=1, border_color=C["border"])
        box.pack(fill="x", padx=16, pady=(0, 10))
        self.block_title(box, "DBW control")
        # DBW control = Longitudinal control (speed: engage, PID / manual pedals, settings)
        #             + Lateral control (GPS navigation routes for the comma 3X)
        dbw_box = box
        box = self.sub_block(dbw_box, "Longitudinal control")
        seg_kw = dict(font=self.font(13, True), height=34, corner_radius=10, fg_color=C["soft"],
                      unselected_color=C["soft"], unselected_hover_color=C["soft_hi"],
                      selected_color=("#bfdbfe", "#2563eb"), selected_hover_color=("#93c5fd", "#1d4ed8"),
                      text_color=C["text"])
        ent_kw = dict(height=34, corner_radius=8, border_color=C["border"], font=self.font(13))
        eng = ctk.CTkFrame(box, fg_color="transparent")
        eng.pack(fill="x", padx=14, pady=(4, 4))
        self.state_badge = ctk.CTkLabel(eng, text="", width=110, height=40, corner_radius=10, font=self.font(16, True))
        self.state_badge.pack(side="left", padx=(0, 10))
        ctk.CTkButton(eng, text="▶  ENGAGE", command=self.engage, fg_color=("#16a34a", "#15803d"),
                      hover_color=("#15803d", "#166534"), text_color="white", corner_radius=10, height=40,
                      width=150, font=self.font(15, True)).pack(side="left", padx=(0, 6))
        self.button(eng, "⏻  DISENGAGE", self.disengage, "danger", width=150, height=40, size=15).pack(side="left")
        self.eng_info = self.lbl(eng, "", size=13)
        self.eng_info.pack(side="left", padx=16)
        # ROS bag recording: into <run>/ros/ of the run picked on the Data control page.
        # Its own block, above the DBW control block: start the bag first, then engage.
        recbox = ctk.CTkFrame(pg, fg_color=C["tile"], corner_radius=12, border_width=1, border_color=C["border"])
        recbox.pack(fill="x", padx=16, pady=(0, 10), before=dbw_box)
        self.block_title(recbox, "ROS bag recording")
        rec = ctk.CTkFrame(recbox, fg_color="transparent")
        rec.pack(fill="x", padx=14, pady=(4, 10))
        # comma clock sync, left of Record: the comma has no working RTC, so after a boot its clock is wrong
        # until NTP sets it; start the bag when this is green, or the comma data won't line up with the bag
        self.cclock_status = self.pill(rec, width=330)
        self.cclock_status.pack(side="left", padx=(0, 12))
        self.set_pill(self.cclock_status, "idle", "comma clock: checking…")
        self.cclock_job, self.cclock_next, self.cclock_res = None, 0.0, None
        self.button(rec, "●  Record", self.start_recording, "danger", width=120, height=34).pack(side="left", padx=(0, 6))
        self.button(rec, "■  Stop", self.stop_recording, width=100, height=34).pack(side="left")
        self.road_rec_status = self.pill(rec, width=420)
        self.road_rec_status.pack(side="left", padx=12)
        self.road_rec_dest = self.lbl(rec, "", muted=True, size=12)
        self.road_rec_dest.pack(side="left", padx=4)
        top = ctk.CTkFrame(box, fg_color="transparent")
        top.pack(fill="x", padx=14, pady=(6, 6))
        self.lbl(top, "Control mode", bold=True).pack(side="left", padx=(0, 10))
        self.mode_names = {"pid": "PID speed control", "manual": "Manual pedal positions"}
        self.mode_seg = ctk.CTkSegmentedButton(
            top, values=list(self.mode_names.values()), **seg_kw,
            command=lambda v: self.set_mode(next(k for k, n in self.mode_names.items() if n == v)))
        self.mode_seg.pack(side="left")
        self.mode_shown = "pid"
        self.mode_seg.set(self.mode_names["pid"])
        self.ctrl_state = self.lbl(top, "", muted=True, size=12)
        self.ctrl_state.pack(side="left", padx=16)

        # PID: typed target or route CSV
        self.pid_frame = ctk.CTkFrame(box, fg_color="transparent")
        r1 = ctk.CTkFrame(self.pid_frame, fg_color="transparent")
        r1.pack(fill="x")
        self.lbl(r1, "Target speed", muted=True).pack(side="left", padx=(0, 6))
        self.target_var = tk.StringVar(value="5")
        e = ctk.CTkEntry(r1, textvariable=self.target_var, width=70, **ent_kw)
        e.pack(side="left")
        e.bind("<Return>", lambda _e: self.set_target())
        self.lbl(r1, "mph", muted=True).pack(side="left", padx=(4, 8))
        self.button(r1, "Set target", self.set_target, "primary", width=110, height=34).pack(side="left")
        self.lbl(r1, "      or follow a route:", muted=True).pack(side="left", padx=(0, 6))
        routes = sorted(glob.glob(os.path.join(DBW_DIR, "route_*.csv")), key=os.path.getmtime)
        self.route_csv_var = tk.StringVar(value=routes[-1] if routes else "")
        ctk.CTkEntry(r1, textvariable=self.route_csv_var, width=330, **ent_kw).pack(side="left", fill="x", expand=True)
        self.button(r1, "Browse…", self.pick_route, width=90, height=34).pack(side="left", padx=(6, 10))
        self.lbl(r1, "scale", muted=True).pack(side="left", padx=(0, 4))
        self.route_scale = tk.StringVar(value="1.0")
        ctk.CTkEntry(r1, textvariable=self.route_scale, width=56, **ent_kw).pack(side="left")
        self.lbl(r1, "lookahead s", muted=True).pack(side="left", padx=(10, 4))
        self.route_look = tk.StringVar(value="4")
        ctk.CTkEntry(r1, textvariable=self.route_look, width=50, **ent_kw).pack(side="left")
        self.button(r1, "▶  Start route", self.start_route, "primary", width=130, height=34).pack(side="left", padx=(10, 4))
        self.button(r1, "■  Stop route", self.stop_route, width=120, height=34).pack(side="left")
        self.profile_btn = self.button(r1, "Create profile  ▾", self.profile_menu, width=150, height=34)
        self.profile_btn.pack(side="left", padx=(4, 0))
        self.profile_job = None   # (Popen, bag, route csv) while a route is being made
        self.route_state = self.lbl(self.pid_frame, "", muted=True, size=12)
        self.route_state.pack(anchor="w", pady=(4, 0))

        # Manual: one constant pedal
        self.man_frame = ctk.CTkFrame(box, fg_color="transparent")
        self.pedal_names = {"accel": "Accelerator", "brake": "Brake"}
        self.pedal_seg = ctk.CTkSegmentedButton(self.man_frame, values=list(self.pedal_names.values()), **seg_kw)
        self.pedal_seg.set("Accelerator")
        self.pedal_seg.pack(side="left")
        self.lbl(self.man_frame, "pedal position", muted=True).pack(side="left", padx=(10, 6))
        self.pedal_var = tk.StringVar(value="5")
        e = ctk.CTkEntry(self.man_frame, textvariable=self.pedal_var, width=70, **ent_kw)
        e.pack(side="left")
        e.bind("<Return>", lambda _e: self.apply_pedal())
        self.lbl(self.man_frame, "%", muted=True).pack(side="left", padx=(4, 8))
        self.button(self.man_frame, "Apply", self.apply_pedal, "primary", width=90, height=34).pack(side="left")
        self.button(self.man_frame, "Release (both 0 %)", lambda: self.console_cmd("p0"),
                    width=160, height=34).pack(side="left", padx=8)
        self.man_note = self.lbl(self.man_frame, "", muted=True, size=12)
        self.man_note.pack(side="left", padx=8)
        self.pid_frame.pack(fill="x", padx=14, pady=(0, 6))
        # speed_pid settings (the console's amax / bmax / arate / astep / ahold / kp / ki)
        self.set_row = ctk.CTkFrame(box, fg_color="transparent")
        self.set_row.pack(fill="x", padx=14, pady=(0, 10))
        self.lbl(self.set_row, "Settings", bold=True).pack(side="left", padx=(0, 10))
        self.settings = {}       # console command -> (state key, StringVar, last value shown)
        for cmd, key, label, w in (("amax", "accel_max_pct", "accel cap %", 52), ("bmax", "brake_max_pct", "brake cap %", 52),
                                   ("arate", "accel_rate", "accel rise /s", 60), ("astep", "accel_step", "accel step", 60),
                                   ("ahold", "accel_hold_s", "step hold s", 52), ("kp", "p_gain", "kp", 60),
                                   ("ki", "i_gain", "ki", 60)):
            self.lbl(self.set_row, label, muted=True, size=12).pack(side="left", padx=(8, 4))
            var = tk.StringVar()
            e = ctk.CTkEntry(self.set_row, textvariable=var, width=w, **ent_kw)
            e.pack(side="left")
            e.bind("<Return>", lambda _e: self.apply_settings())
            self.settings[cmd] = [key, var, None]
        self.button(self.set_row, "Apply settings", self.apply_settings, "primary", width=130,
                    height=34).pack(side="left", padx=(12, 0))
        self._build_lateral(dbw_box, seg_kw, ent_kw)

    def sub_block(self, parent, text):
        """A titled block inside a block (DBW control > Longitudinal / Lateral control)."""
        f = ctk.CTkFrame(parent, fg_color=C["card"], corner_radius=10, border_width=1, border_color=C["border"])
        f.pack(fill="x", padx=14, pady=(2, 10))
        ctk.CTkLabel(f, text=text, text_color=C["accent"], font=self.font(13, True),
                     anchor="w").pack(fill="x", padx=14, pady=(6, 0))
        return f

    # ---- Lateral control: GPS navigation routes (GPS desires CSVs) for the comma 3X.
    # The comma's FrogPilot has our GPS-desires change (comma/frogpilot_mods/README.md): within 5 m of a
    # point in the CSV it asks the driving model to turn (1 left, 2 right) or change lanes (3, 4).
    GD_TABS = {"load": "Load GPS navigation route", "create": "Create new GPS navigation route"}

    def _build_lateral(self, parent, seg_kw, ent_kw):
        lat = self.sub_block(parent, "Lateral control")
        self.gd_seg = ctk.CTkSegmentedButton(
            lat, values=list(self.GD_TABS.values()), **seg_kw,
            command=lambda v: self.show_gd_tab(next(k for k, n in self.GD_TABS.items() if n == v)))
        self.gd_seg.pack(anchor="w", padx=14, pady=(4, 6))
        self.gd_pages = {}

        # Load: pick a CSV on this PC and copy it to the comma over ssh
        pg = ctk.CTkFrame(lat, fg_color="transparent")
        self.gd_pages["load"] = pg
        r = ctk.CTkFrame(pg, fg_color="transparent")
        r.pack(fill="x")
        self.lbl(r, "GPS desire CSV", muted=True).pack(side="left", padx=(0, 6))
        self.gd_path_var = tk.StringVar(value=self.newest_gd_csv())
        ctk.CTkEntry(r, textvariable=self.gd_path_var, width=420, **ent_kw).pack(side="left", fill="x", expand=True)
        self.button(r, "Browse…", self.gd_browse, width=90, height=34).pack(side="left", padx=(6, 10))
        self.lbl(r, "copy to", muted=True).pack(side="left", padx=(0, 6))
        self.gd_dest_var = tk.StringVar(value=next(iter(GD_DESTS)))
        ctk.CTkOptionMenu(r, variable=self.gd_dest_var, values=list(GD_DESTS), width=400, height=34,
                          corner_radius=8, fg_color=C["soft"], button_color=C["soft"],
                          button_hover_color=C["soft_hi"], text_color=C["text"], font=self.font(12),
                          dropdown_font=self.font(12)).pack(side="left")
        self.gd_copy_btn = self.button(r, "⇪  Copy to comma", self.gd_copy, "primary", width=160, height=34)
        self.gd_copy_btn.pack(side="left", padx=(10, 4))
        self.gd_check_btn = self.button(r, "Check comma", self.gd_check, width=120, height=34)
        self.gd_check_btn.pack(side="left")
        info = ctk.CTkFrame(pg, fg_color="transparent")     # one line, like the Create tab
        info.pack(fill="x", pady=(4, 0))
        self.gd_file_info = self.lbl(info, "", muted=True, size=12)
        self.gd_file_info.pack(side="left")
        self.gd_comma_info = self.lbl(info, f"comma ({COMMA_HOST}): not checked yet -- press Check comma",
                                      muted=True, size=12)
        self.gd_comma_info.pack(side="right")
        self.gd_path_var.trace_add("write", lambda *_: self.gd_show_file())
        self.gd_show_file()

        # Create: a GPS desire CSV from a comma 20 Hz table (make_gps_desires.py)
        pg = ctk.CTkFrame(lat, fg_color="transparent")
        self.gd_pages["create"] = pg
        r = ctk.CTkFrame(pg, fg_color="transparent")
        r.pack(fill="x")
        self.lbl(r, "comma 20 Hz table", muted=True).pack(side="left", padx=(0, 6))
        tables = self.recent_20hz(1)
        self.gd_src_var = tk.StringVar(value=tables[0][0] if tables else "")
        ctk.CTkEntry(r, textvariable=self.gd_src_var, width=420, **ent_kw).pack(side="left", fill="x", expand=True)
        self.gd_recent_btn = self.button(r, "Recent  ▾", self.gd_recent_menu, width=100, height=34)
        self.gd_recent_btn.pack(side="left", padx=(6, 4))
        self.button(r, "Browse…", self.gd_browse_src, width=90, height=34).pack(side="left", padx=(0, 10))
        self.gd_params = {}
        for flag, label, default, w in (("--window", "window s", "10", 50), ("--min-angle", "min turn °", "40", 50),
                                        ("--rate-thresh", "yaw rate rad/s", "0.12", 56)):
            self.lbl(r, label, muted=True, size=12).pack(side="left", padx=(8, 4))
            var = tk.StringVar(value=default)
            ctk.CTkEntry(r, textvariable=var, width=w, **ent_kw).pack(side="left")
            self.gd_params[flag] = var
        self.gd_create_btn = self.button(r, "▶  Create route", self.gd_create, "primary", width=150, height=34)
        self.gd_create_btn.pack(side="left", padx=(12, 4))
        self.button(r, "Show plots", lambda: self.gd_show_plots(), width=110, height=34).pack(side="left")
        self.gd_create_info = self.lbl(pg, "Finds the turns from the fused yaw rate (as extract_turns.py) and "
                                       "writes the GPS points of a window around each turn, signal 1 = left, "
                                       "2 = right, and plots the result.  Output: <run>/gps_routes/gps_desires_<route>.csv",
                                       muted=True, size=12)
        self.gd_create_info.pack(anchor="w", pady=(4, 0))
        self.gd_job = None   # (Popen, output csv) while a route is being made
        self.gd_tab = None
        self.show_gd_tab("load")

    def show_gd_tab(self, key):
        self.gd_seg.set(self.GD_TABS[key])
        if key == self.gd_tab:
            return
        if self.gd_tab:
            self.gd_pages[self.gd_tab].pack_forget()
        self.gd_pages[key].pack(fill="x", padx=14, pady=(0, 10))
        self.gd_tab = key

    @staticmethod
    def newest_gd_csv():
        files = glob.glob(os.path.join(DATA_ROOT, "*", "gps_routes", "*.csv"))
        return max(files, key=os.path.getmtime) if files else ""

    @staticmethod
    def recent_20hz(n=15):
        """Newest comma 20 Hz tables in the run folders and ~/comma_data -> [(path, mtime)]."""
        files = set(glob.glob(os.path.join(DATA_ROOT, "*", "comma", "**", "comma_data_20hz_*.csv"), recursive=True))
        files |= set(glob.glob(os.path.join(HOME, "comma_data", "**", "comma_data_20hz_*.csv"), recursive=True))
        out = sorted(((f, os.path.getmtime(f)) for f in files), key=lambda x: x[1], reverse=True)
        return out[:n]

    def gd_show_file(self):
        path = os.path.expanduser(self.gd_path_var.get().strip())
        if not path:
            self.gd_file_info.configure(text="pick a GPS desire CSV (latitude,longitude,signal) or make one in "
                                             "the Create tab")
            return
        if not os.path.isfile(path):
            self.gd_file_info.configure(text="file not found")
            return
        try:
            m = gd_module()
            text = "file OK: " + m.describe(m.check_csv(path))
        except Exception as e:  # ValueError from check_csv, or the module failed to load
            text = f"the comma would reject this file: {e}"
        when = datetime.datetime.fromtimestamp(os.path.getmtime(path))
        self.gd_file_info.configure(text=f"{text}   ·   changed {when:%Y-%m-%d %H:%M}")

    def gd_browse(self):
        run = self.run_path(need=False)
        start = os.path.join(run, "gps_routes") if run and os.path.isdir(os.path.join(run, "gps_routes")) else DATA_ROOT
        path = filedialog.askopenfilename(title="GPS desire CSV (latitude, longitude, signal)", initialdir=start,
                                          filetypes=[("GPS desire CSV", "*.csv")])
        if path:
            self.gd_path_var.set(path)

    def gd_copy(self):
        """Copy the picked CSV to the comma: check it like the comma does, keep a copy of the file it
        replaces, upload under a temporary name and rename (the comma re-reads the file every 5 s, so it
        never sees half a file), then compare checksums."""
        import hashlib
        import shlex
        path = os.path.expanduser(self.gd_path_var.get().strip())
        dest = GD_DESTS[self.gd_dest_var.get()]
        if not os.path.isfile(path):
            messagebox.showwarning("Load GPS navigation route", "Pick an existing GPS desire CSV first.")
            return
        try:
            m = gd_module()
            counts = m.check_csv(path)
        except Exception as e:
            messagebox.showerror("Load GPS navigation route", f"The comma would reject this file:\n{e}")
            return
        if not counts:
            messagebox.showerror("Load GPS navigation route", "This file has no turn or lane change points "
                                 "(every signal is 0); the comma would turn GPS desires off.")
            return
        if not messagebox.askyesno(
                "Load GPS navigation route",
                f"Copy\n{path}\n({m.describe(counts)})\n\nto the comma ({COMMA_HOST}) as\n{dest} ?\n\n"
                "The comma starts using it within 5 seconds, also while driving.", default="no"):
            return
        with open(path, "rb") as f:
            local_sha = hashlib.sha256(f.read()).hexdigest()
        self.gd_copy_btn.configure(state="disabled", text="Copying…")
        self.msg(f"gps route: copying {os.path.basename(path)} to {COMMA_HOST}:{dest}", "gui")
        q = shlex.quote(dest)

        def work():
            rc, out = comma_ssh(
                f"test -f /data/openpilot/selfdrive/modeld/gps_desires.py || echo NO_GPS_DESIRES_CODE; "
                f"if [ -f {q} ]; then mkdir -p {GD_BACKUP_DIR} && "
                f"b={GD_BACKUP_DIR}/$(basename {q} .csv)_$(date +%Y%m%d-%H%M%S).csv && cp -p {q} \"$b\" && "
                f"echo \"BACKUP $b\"; fi")
            if rc == 0:
                try:
                    p = subprocess.run(["scp", "-q", "-o", "BatchMode=yes", "-o", "ConnectTimeout=6", path,
                                        f"{COMMA_HOST}:{dest}.tmp"], capture_output=True, text=True, timeout=60)
                    rc, err = p.returncode, (p.stdout + p.stderr).strip()
                except (OSError, subprocess.TimeoutExpired) as e:
                    rc, err = 1, str(e)
                if rc == 0:
                    rc2, sha = comma_ssh(f"mv -f {q}.tmp {q} && sha256sum {q}")
                    ok = rc2 == 0 and sha.split()[:1] == [local_sha]
                    result = ("ok" if ok else "fail", out, sha if not ok else "")
                else:
                    result = ("fail", out, f"scp failed: {err}")
            else:
                result = ("fail", "", f"cannot reach the comma over ssh ({COMMA_HOST}): {out}")
            self.root.after(0, lambda: self.gd_copy_done(path, dest, *result))
        threading.Thread(target=work, daemon=True).start()

    def gd_copy_done(self, path, dest, status, out, err):
        self.gd_copy_btn.configure(state="normal", text="⇪  Copy to comma")
        for line in out.splitlines():
            if line.startswith("BACKUP "):
                self.msg(f"gps route: the old file was kept on the comma as {line[7:]}", "gui")
        if status != "ok":
            self.msg(f"gps route: copy FAILED: {err or 'checksum mismatch'}", "err")
            messagebox.showerror("Load GPS navigation route", f"Copy failed:\n{err or 'checksum mismatch'}")
            return
        self.msg(f"gps route: {os.path.basename(path)} is on the comma as {dest} (checksum OK)", "good")
        if "NO_GPS_DESIRES_CODE" in out:
            self.msg("gps route: WARNING: the comma has no gps_desires.py, so it won't use the file "
                     "(reinstall the change: comma/frogpilot_mods/README.md)", "warn")
        self.gd_check()

    def gd_check(self):
        """Which GPS desire file the comma uses (the first of GD_DEVICE_PATHS that exists)."""
        self.gd_check_btn.configure(state="disabled")
        self.gd_comma_info.configure(text=f"comma ({COMMA_HOST}): checking…")
        cmd = ("for f in " + " ".join(GD_DEVICE_PATHS) + "; do [ -f $f ] && echo \"FILE $f $(stat -c %Y $f) "
               "$(awk -F, 'NR>1 && $3+0!=0' $f | wc -l)\"; done; "
               "test -f /data/openpilot/selfdrive/modeld/gps_desires.py && echo CODE_OK; true")

        def work():
            rc, out = comma_ssh(cmd)
            self.root.after(0, lambda: self.gd_check_done(rc, out))
        threading.Thread(target=work, daemon=True).start()

    def gd_check_done(self, rc, out):
        self.gd_check_btn.configure(state="normal")
        if rc != 0:
            text = f"comma ({COMMA_HOST}): not reachable over ssh -- {out.splitlines()[-1] if out else 'no reply'}"
            self.gd_comma_info.configure(text=text)
            self.msg("gps route: " + text, "err")
            return
        files = [ln.split() for ln in out.splitlines() if ln.startswith("FILE ")]
        if "CODE_OK" not in out:
            text = "comma: GPS desires code not installed (comma/frogpilot_mods/README.md), files are not used"
        elif not files:
            text = "comma: no GPS desire file, GPS desires are off"
        else:
            _, f, mtime, n = files[0]
            when = datetime.datetime.fromtimestamp(int(mtime))
            text = f"comma uses {f}  ({n} points, changed {when:%Y-%m-%d %H:%M})"
            if len(files) > 1:
                text += "   ·   not used: " + ", ".join(x[1] for x in files[1:])
        self.gd_comma_info.configure(text=text)
        self.msg("gps route: " + text, "gui")

    def gd_browse_src(self):
        run = self.run_path(need=False)
        start = os.path.join(run, "comma") if run and os.path.isdir(os.path.join(run, "comma")) else DATA_ROOT
        path = filedialog.askopenfilename(title="comma 20 Hz table (comma_data_20hz_*.csv)", initialdir=start,
                                          filetypes=[("comma 20 Hz table", "comma_data_20hz_*.csv"), ("CSV", "*.csv")])
        if path:
            self.gd_src_var.set(path)

    def gd_recent_menu(self):
        menu = tk.Menu(self.root, tearoff=0, bg="#1e293b", fg="#e2e8f0", activebackground="#2563eb",
                       activeforeground="white", disabledforeground="#94a3b8", bd=0, relief="flat",
                       font=("DejaVu Sans Mono", 11))
        menu.add_command(label="comma 20 Hz tables, newest first:", state="disabled")
        menu.add_separator()
        tables = self.recent_20hz()
        for path, mtime in tables:
            rel = os.path.relpath(path, DATA_ROOT)
            where = rel.split(os.sep)[0] if not rel.startswith("..") else "~/comma_data"
            m = re.match(r"comma_data_20hz_(?:[0-9a-fA-F]{16}_)?(.+)\.csv$", os.path.basename(path))
            made = "  ✓ route made" if os.path.isfile(gd_module().default_out(path)) else ""
            menu.add_command(label=f"{datetime.datetime.fromtimestamp(mtime):%a %d %b %H:%M}   "
                                   f"{(m.group(1) if m else os.path.basename(path)):<26}   {where}{made}",
                             command=lambda p=path: self.gd_src_var.set(p))
        if not tables:
            menu.add_command(label="(no comma 20 Hz tables found -- Process the comma data first)", state="disabled")
        b = self.gd_recent_btn
        menu.tk_popup(b.winfo_rootx(), b.winfo_rooty() + b.winfo_height() + 2)

    def gd_create(self):
        import sys as _sys
        if self.gd_job:
            return
        src = os.path.expanduser(self.gd_src_var.get().strip())
        if not os.path.isfile(src):
            messagebox.showwarning("Create new GPS navigation route", "Pick an existing comma 20 Hz table first.")
            return
        args = []
        for flag, var in self.gd_params.items():
            try:
                v = float(var.get())
            except ValueError:
                messagebox.showerror("Create new GPS navigation route", f"{flag[2:]}: not a number")
                return
            if v <= 0:
                messagebox.showerror("Create new GPS navigation route", f"{flag[2:]} must be more than 0")
                return
            args += [flag, var.get().strip()]
        out = gd_module().default_out(src)
        if os.path.isfile(out) and not messagebox.askyesno(
                "Create new GPS navigation route", f"{out}\nexists. Replace it?", default="no"):
            return
        cmd = [_sys.executable, GD_SCRIPT, src, "--out", out, "--plot"] + args
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                    start_new_session=True)
        except OSError as e:
            messagebox.showerror("Create new GPS navigation route", str(e))
            return
        self.gd_job = (proc, out)
        self.gd_create_btn.configure(state="disabled", text="Creating…")
        self.msg(f"gps route: finding turns in {os.path.basename(src)}", "gui")
        self.root.after(300, self.gd_create_poll)

    GD_PLOTS = (("Overview", "_overview.png",
                 "Good result: every real turn is shaded and nothing else is; blue (left) where the steering angle "
                 "is +, orange (right) where it is -; the dashed 5 m circles (where the comma triggers) sit on the "
                 "turns. A turn the eye sees but that is not shaded was missed (lower min turn / yaw rate)."),
                ("Per turn", "_turns.png",
                 "Each window should start before the wheel turns and end after it straightens, and the track "
                 "should be a clean curve: jumps or straight jagged lines mean poor GPS there, so the comma may "
                 "trigger in the wrong place. Bottom row: all turns on one entry heading."))

    def gd_show_plots(self, csv_path=None):
        """The quality plots of a GPS desire CSV (made by Create route, next to the CSV) in a window."""
        csv_path = csv_path or os.path.expanduser(self.gd_path_var.get().strip())
        base = os.path.splitext(csv_path)[0]
        pages = [(n, base + suf, hint) for n, suf, hint in self.GD_PLOTS if os.path.isfile(base + suf)]
        if not pages:
            messagebox.showinfo("GPS navigation route plots",
                                f"No plots for\n{csv_path or '(no file picked)'}\n\n"
                                "Create route makes them, next to the CSV it writes.")
            return
        try:
            from PIL import Image
        except ImportError as e:
            messagebox.showerror("GPS navigation route plots", f"cannot show images ({e})")
            return
        win = ctk.CTkToplevel(self.root)
        win.title(f"GPS navigation route: {os.path.basename(csv_path)}")
        win.configure(fg_color=C["bg"])
        sw, shh = self.root.winfo_screenwidth(), self.root.winfo_screenheight()
        win.geometry(f"{int(sw * 0.86)}x{int(shh * 0.86)}+{int(sw * 0.07)}+{int(shh * 0.05)}")
        bar = ctk.CTkFrame(win, fg_color="transparent")
        bar.pack(fill="x", padx=14, pady=(12, 4))
        seg = ctk.CTkSegmentedButton(bar, values=[n for n, _, _ in pages], font=self.font(13, True), height=34,
                                     corner_radius=10, fg_color=C["soft"], unselected_color=C["soft"],
                                     unselected_hover_color=C["soft_hi"], selected_color=("#bfdbfe", "#2563eb"),
                                     selected_hover_color=("#93c5fd", "#1d4ed8"), text_color=C["text"])
        seg.pack(side="left")
        self.button(bar, "Close", win.destroy, width=90, height=34).pack(side="right")
        self.button(bar, "Open folder", lambda: subprocess.Popen(
            ["xdg-open", os.path.dirname(csv_path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True), width=110, height=34).pack(side="right", padx=6)
        hint = ctk.CTkLabel(win, text="", text_color=C["muted"], font=self.font(12), anchor="w", justify="left")
        hint.pack(fill="x", padx=16, pady=(0, 4))
        body = ctk.CTkScrollableFrame(win, fg_color=C["card"], corner_radius=12)
        body.pack(fill="both", expand=True, padx=14, pady=(0, 14))
        img_lbl = ctk.CTkLabel(body, text="")
        img_lbl.pack(pady=6)
        cache = {}

        def show(name):
            path, text = next((p, h) for n, p, h in pages if n == name)
            seg.set(name)
            hint.configure(text=text, wraplength=max(win.winfo_width() - 40, 400))
            img = Image.open(path)
            w = max(min(body.winfo_width() - 40, img.width * 2), 400)
            if name == "Overview":       # fit the whole figure in the window
                w = min(w, int((win.winfo_height() - 150) * img.width / img.height))
            if (name, w) not in cache:
                cache[(name, w)] = ctk.CTkImage(img, size=(w, round(img.height * w / img.width)))
            img_lbl.configure(image=cache[(name, w)])
        seg.configure(command=show)
        win.after(250, lambda: (show(pages[0][0]), win.lift(), win.focus_force()))
        self.msg(f"gps route: plots of {os.path.basename(csv_path)}: " + ", ".join(p for _, p, _ in pages), "gui")

    def gd_create_poll(self):
        proc, out = self.gd_job
        if proc.poll() is None:
            self.root.after(300, self.gd_create_poll)
            return
        self.gd_job = None
        self.gd_create_btn.configure(state="normal", text="▶  Create route")
        text = (proc.stdout.read() or "").strip()
        for line in text.splitlines():
            if line.strip() and not line.startswith(("(the comma", "plot: ")):
                self.msg("gps route:   " + line.strip(), "err" if line.startswith(("ERROR", "Traceback")) else None)
        if proc.returncode == 0 and os.path.isfile(out):
            m = re.search(r"wrote .*?: (.*)$", text, re.M)
            self.gd_create_info.configure(text=f"made {out}: {m.group(1) if m else ''}  ·  set in the Load tab")
            self.gd_path_var.set(out)
            self.show_gd_tab("load")
            self.msg("gps route: route made; Load GPS navigation route > Copy to comma sends it to the comma", "good")
            self.gd_show_plots(out)
        else:
            last = text.splitlines()[-1] if text else f"exit code {proc.returncode}"
            self.gd_create_info.configure(text=f"FAILED: {last}")
            messagebox.showerror("Create new GPS navigation route", f"Could not make a route:\n\n{last}")

    MON_ROWS = (("xsens", "Xsens GPS/IMU"), ("ouster", "Ouster lidar"), ("bev", "BEV cameras"),
                ("car_serial", "car_serial (ESP32)"),
                ("speed_pid", "speed_pid"), ("ESP32 status", "ESP32 status"), ("route_speed", "route_speed"),
                ("gui bridge", "GUI bridge"))

    def _build_monitor(self, pg):
        mon = ctk.CTkFrame(pg, fg_color="transparent")
        mon.pack(fill="both", expand=True, padx=16, pady=(0, 16))
        mon.columnconfigure(0, weight=3, uniform="mon")
        mon.columnconfigure(1, weight=2, uniform="mon")
        mon.rowconfigure(0, weight=1)
        self.mon_grid = mon       # BEV view widens the right column (show_right)
        left = ctk.CTkFrame(mon, fg_color=C["tile"], corner_radius=12, border_width=1, border_color=C["border"])
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        head = ctk.CTkFrame(left, fg_color="transparent")
        head.pack(fill="x", padx=14, pady=(10, 4))
        self.block_title(head, "Background processes", side="left")
        self.lbl(head, "   status · last line of each tmux pane", muted=True, size=12).pack(side="left")
        self.mon = {}
        for key, name in self.MON_ROWS:
            r = ctk.CTkFrame(left, fg_color="transparent")
            r.pack(fill="x", padx=14, pady=0)
            # compact rows: labels sized to their text (CTk's default label height, 28 px, left big gaps)
            dot = ctk.CTkLabel(r, text="●", width=18, height=17, text_color=C["muted"], font=self.font(15))
            dot.pack(side="left", anchor="n")
            namecol = ctk.CTkFrame(r, fg_color="transparent", width=150)
            namecol.pack(side="left", anchor="n")
            ctk.CTkLabel(namecol, text=name, width=150, height=17, anchor="w", text_color=C["text"],
                         font=self.font(13, True)).pack(anchor="w")
            col = ctk.CTkFrame(r, fg_color="transparent")
            col.pack(side="left", fill="x", expand=True)
            summ = ctk.CTkLabel(col, text="", height=17, anchor="w", justify="left", text_color=C["text"],
                                font=self.font(13))
            summ.pack(fill="x")
            last = ctk.CTkLabel(col, text="", height=15, anchor="w", justify="left", text_color=C["muted"],
                                font=self.font(11, mono=True))
            last.pack(fill="x")
            self.mon[key] = (dot, summ, last)
        right = ctk.CTkFrame(mon, fg_color=C["tile"], corner_radius=12, border_width=1, border_color=C["border"])
        right.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        # Messages or the BEV view (the BEV's window, moved in as soon as it opens), one at a time
        rhead = ctk.CTkFrame(right, fg_color="transparent")
        rhead.pack(fill="x", padx=14, pady=(10, 6))
        self.right_names = {"msgs": "Messages", "bev": "BEV view", "speed": "Speed view"}
        self.right_seg = ctk.CTkSegmentedButton(
            rhead, values=list(self.right_names.values()), font=self.title_font, height=30, corner_radius=10,
            fg_color=C["soft"], unselected_color=C["soft"], unselected_hover_color=C["soft_hi"],
            selected_color=("#bfdbfe", "#2563eb"), selected_hover_color=("#93c5fd", "#1d4ed8"),
            text_color=C["text"],
            command=lambda v: self.show_right(next(k for k, n in self.right_names.items() if n == v)))
        self.right_seg.pack(side="left")
        self.bev_state = self.lbl(rhead, "", muted=True, size=12)
        self.bev_state.pack(side="right")
        self.road_log = ctk.CTkTextbox(right, font=self.font(12, mono=True), wrap="word", fg_color=C["console"],
                                       text_color=C["console_fg"], corner_radius=10, border_width=0)
        host = tk.Frame(right, bg="#0b1120", highlightthickness=0, bd=0)
        self.bev_msg = ctk.CTkLabel(host, text="", text_color="#94a3b8", fg_color="#0b1120", font=self.font(14),
                                    justify="center")
        self.bev_msg.place(relx=0.5, rely=0.5, anchor="center")
        host.bind("<Configure>", lambda e: self.fit_bev())
        self.bev_host = host
        self.right_pages = {"msgs": self.road_log, "bev": host, "speed": self._build_speed_view(right)}
        self.right_shown = None
        self.show_right("msgs")
        for tag, col in (("time", "#475569"), ("err", "#f87171"), ("good", "#4ade80"), ("warn", "#fbbf24"),
                         ("gui", "#e2e8f0")):
            self.road_log.tag_config(tag, foreground=col)
        self.road_log.configure(state="disabled")

    def show_right(self, key):
        """Messages or BEV view in the right block of the Road test tab."""
        self.right_seg.set(self.right_names[key])
        if key == self.right_shown:
            return
        if self.right_shown:
            self.right_pages[self.right_shown].pack_forget()
        self.right_pages[key].pack(fill="both", expand=True, padx=10, pady=(0, 10))
        self.right_shown = key
        self.bev_state.configure(text="")
        # Background processes 3 : 2 Messages, or 1 : 2 BEV view / Speed view (wide pictures)
        self.mon_grid.columnconfigure(0, weight=1 if key in ("bev", "speed") else 3)
        self.mon_grid.columnconfigure(1, weight=2)
        if key == "bev":
            self.root.update_idletasks()
            self.bev_tick()
            self.fit_bev()
        elif key == "speed":
            self.root.update_idletasks()
            self.speed_draw()

    # ---- Speed view: target (original), target after the BEV safety cap, actual speed, live
    SPEED_HIST = ("10 s", "30 s", "60 s", "120 s", "300 s")

    def _build_speed_view(self, parent):
        from collections import deque
        page = ctk.CTkFrame(parent, fg_color="transparent")
        top = ctk.CTkFrame(page, fg_color="transparent")
        top.pack(fill="x", pady=(0, 4))
        self.lbl(top, "History", muted=True, size=12).pack(side="left", padx=(2, 6))
        self.sp_seg = ctk.CTkSegmentedButton(
            top, values=list(self.SPEED_HIST), font=self.font(12, True), height=28, corner_radius=8,
            fg_color=C["soft"], unselected_color=C["soft"], unselected_hover_color=C["soft_hi"],
            selected_color=("#bfdbfe", "#2563eb"), selected_hover_color=("#93c5fd", "#1d4ed8"),
            text_color=C["text"], command=lambda v: (setattr(self, "sp_hist_s", int(v.split()[0])), self.speed_draw()))
        self.sp_seg.set("60 s")
        self.sp_seg.pack(side="left")
        self.sp_hist_s = 60
        self.sp_vals = {}
        self.lbl(top, "mph", muted=True, size=12).pack(side="right", padx=(4, 2))
        for key, name, col in (("act", "actual", "#22c55e"), ("fin", "after BEV", "#f59e0b"),
                               ("raw", "original", "#94a3b8")):   # packed right to left
            v = ctk.CTkLabel(top, text="–", width=44, anchor="e", text_color=col, font=self.font(14, True))
            v.pack(side="right")
            self.lbl(top, name, muted=True, size=12).pack(side="right", padx=(14, 4))
            self.sp_vals[key] = v
        self.sp_host = tk.Frame(page, bg="#0b1120", highlightthickness=0, bd=0)
        self.sp_host.pack(fill="both", expand=True)
        self.sp_canvas = None                    # matplotlib, made the first time the tab is shown
        self.sp_speed = deque(maxlen=3300)       # (time, mph) actual speed, 10 Hz, 300 s + margin
        self.sp_tgt = deque(maxlen=1300)         # (time, original target, target after BEV cap), 4 Hz
        self.root.after(1500, self.speed_sample)
        return page

    def speed_sample(self):
        """Every 250 ms, from the gui bridge's state (and speed_pid's for a typed target). The bridge keeps
        12 s of speed and route-target history, so a GUI busy for a few seconds leaves no gap. Gaps that
        remain are printed to ~/data_acquisition/gui.log with their cause (GUI busy / no data from bridge)."""
        now = time.time()
        late = now - getattr(self, "sp_last_call", now)
        self.sp_last_call = now
        if late > 1.5:
            print(f"speed view: GUI was busy for {late:.1f} s (sampler late)", flush=True)
        try:
            b = self.read_bridge_state()
            if b:
                ag = b.get("ages") or {}
                ages = {k: (v if v is not None else 99.0) for k, v in ag.items()}   # None = never seen
                last = self.sp_speed[-1][0] if self.sp_speed else 0.0
                hist = b.get("speed_hist")
                if hist is None and b.get("speed_mph") is not None and ages.get("xsens", 99) < 1.0:
                    hist = [(b["t"], b["speed_mph"])]           # a bridge from before the Speed view
                for t, v in hist or []:
                    if t > last and v is not None:
                        if last and t - last > 1.0:
                            print(f"speed view: no Xsens speed from the bridge for {t - last:.1f} s", flush=True)
                        self.sp_speed.append((t, v))
                        last = t
                lag = b.get("vel_lag_max")
                if lag is not None and lag > 0.5:
                    print(f"speed view: bridge got Xsens speeds up to {lag:.1f} s late (bridge starved of CPU)",
                          flush=True)
                tlast = self.sp_tgt[-1][0] if self.sp_tgt else 0.0
                for t, raw, fin in b.get("tgt_hist") or []:      # route targets, from the bridge's history
                    if t > tlast and fin is not None:
                        self.sp_tgt.append((t, raw if raw is not None else fin, fin))
                        tlast = t
                final = None
                route_on = ages.get("route", 99) < 2.5 and b.get("route_target") is not None
                if route_on:
                    final = b["route_target"]                    # route_speed's target (BEV cap applied)
                else:
                    st = self.read_pid_state()
                    final = st.get("target_mph") if st else None # typed target: no BEV cap
                raw = (b["route_raw_target"] if ages.get("route_raw", 99) < 1.0
                       and b.get("route_raw_target") is not None else final)
                if final is not None and not (route_on and "tgt_hist" in b) \
                        and (not self.sp_tgt or b["t"] > self.sp_tgt[-1][0]):
                    self.sp_tgt.append((b["t"], raw, final))
            if self.right_shown == "speed" and self.subtab == "road":
                self.speed_draw()
        except Exception as e:                                   # never stop the sampler
            print("speed view:", e)
        finally:
            self.root.after(250, self.speed_sample)

    def _speed_canvas(self):
        import matplotlib
        matplotlib.use("TkAgg")
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure
        bg, fg, grid = "#0b1120", "#94a3b8", "#1e293b"
        fig = Figure(figsize=(6, 3), dpi=100, facecolor=bg)
        ax = fig.add_subplot(111, facecolor=bg)
        for sp in ax.spines.values():
            sp.set_color("#334155")
        ax.tick_params(colors=fg, labelsize=9)
        ax.grid(True, color=grid, lw=0.8)
        ax.set_xlabel("seconds (0 = now)", color=fg, fontsize=9)
        ax.set_ylabel("mph", color=fg, fontsize=9)
        self.sp_l_fin, = ax.plot([], [], color="#f59e0b", lw=2.4, drawstyle="steps-post",
                                 label="target after BEV safety", zorder=3)
        self.sp_l_raw, = ax.plot([], [], color="#cbd5e1", lw=1.4, ls=(0, (4, 3)), drawstyle="steps-post",
                                 label="target (original)", zorder=4)
        self.sp_l_act, = ax.plot([], [], color="#22c55e", lw=2.0, label="actual speed (Xsens)", zorder=5)
        ax.legend(loc="upper left", facecolor="#111827", edgecolor="#334155", labelcolor="#e2e8f0", fontsize=9,
                  ncols=3)
        self.sp_note = ax.text(0.5, 0.5, "", transform=ax.transAxes, ha="center", va="center", color=fg,
                               fontsize=11)
        self.sp_ax, self.sp_fig = ax, fig
        canvas = FigureCanvasTkAgg(fig, master=self.sp_host)
        w = canvas.get_tk_widget()
        w.configure(bg=bg, highlightthickness=0)
        w.pack(fill="both", expand=True)
        w.bind("<Configure>", lambda e: (fig.tight_layout(pad=0.6), canvas.draw_idle()), add="+")
        self.sp_canvas = canvas

    def speed_draw(self):
        if self.sp_canvas is None:
            if self.sp_host.winfo_width() < 50:
                return
            self._speed_canvas()
        import numpy as np
        now, H = time.time(), self.sp_hist_s

        def series(rows, ncol, gap):
            """rows (t, v1, ...) newer than the window -> x (s before now), columns; NaN across gaps."""
            rows = [r for r in rows if r[0] >= now - H - 2]
            if not rows:
                return np.array([]), [np.array([])] * ncol
            a = np.array(rows, dtype=float)
            br = np.where(np.diff(a[:, 0]) > gap)[0]
            if len(br):
                a = np.insert(a, br + 1, np.nan, axis=0)
                a[br + 1 + np.arange(len(br)), 0] = a[br + np.arange(len(br)), 0] + 1e-3
            return a[:, 0] - now, [a[:, i] for i in range(1, ncol + 1)]

        xs, (act,) = series(list(self.sp_speed), 1, 1.0)
        tg = list(self.sp_tgt)
        if tg and now - tg[-1][0] < 1.5:
            tg.append((now, tg[-1][1], tg[-1][2]))               # hold the last target up to now
        xt, (raw, fin) = series(tg, 2, 5.0)     # targets are steps: a short sampling pause is no gap
        self.sp_l_act.set_data(xs, act)
        self.sp_l_raw.set_data(xt, raw)
        self.sp_l_fin.set_data(xt, fin)
        vals = np.concatenate([v[np.isfinite(v)] for v in (act, raw, fin)]) if len(xs) or len(xt) else np.array([])
        top = max(5.0, float(vals.max()) * 1.15 + 0.5) if vals.size else 10.0
        self.sp_ax.set_xlim(-H, 0)
        self.sp_ax.set_ylim(0, top)
        fresh = bool(self.sp_speed) and now - self.sp_speed[-1][0] < 2.0
        self.sp_note.set_text("" if fresh or len(xt) else
                              "no speed data: the road test (gui bridge) is not running")
        last_t = tg[-1] if tg and now - tg[-1][0] < 1.5 else None
        self.sp_vals["act"].configure(text=f"{self.sp_speed[-1][1]:.1f}" if fresh else "–")
        self.sp_vals["raw"].configure(text=f"{last_t[1]:.1f}" if last_t else "–")
        self.sp_vals["fin"].configure(text=f"{last_t[2]:.1f}" if last_t else "–")
        self.sp_canvas.draw_idle()

    def msg(self, text, tag=None):
        """Line in the Road test tab's message log."""
        log = self.road_log
        log.configure(state="normal")
        log.insert("end", datetime.datetime.now().strftime("%H:%M:%S "), "time")
        log.insert("end", text + "\n", tag or ())
        if int(log.index("end-1c").split(".")[0]) > 600:
            log.delete("1.0", "100.0")
        log.see("end")
        log.configure(state="disabled")

    def read_bridge_state(self):
        try:
            with open(BRIDGE_STATE) as f:
                st = json.load(f)
            return st if time.time() - st.get("t", 0) < 3.0 else None
        except (OSError, ValueError):
            return None

    def pane_lines(self):
        """{row key: last non-empty line} of each pane in the dbw session."""
        rc, out = sh(["tmux", "list-panes", "-s", "-t", SESSION, "-F", "#{pane_id}\t#{pane_title}"])
        lines = {}
        for line in out.splitlines():
            pid, _, title = line.partition("\t")
            title = re.sub(r"^\d+ ", "", title.strip())
            key = next((k for k, _ in self.MON_ROWS if title.startswith(k)), None)
            if key is None and title == "commands":
                key = "gui bridge"                       # older session: the console pane
            if key:
                rc, txt = sh(["tmux", "capture-pane", "-p", "-J", "-t", pid, "-S", "-20"])
                rows = [l.rstrip() for l in txt.splitlines() if l.strip()]
                lines[key] = rows[-1] if rows else ""
        return lines

    def monitor_tick(self, dbw):
        if not dbw:
            for dot, summ, last in self.mon.values():
                dot.configure(text_color=C["muted"])
                summ.configure(text="not running")
                last.configure(text="")
            self.state_badge.configure(text="—", fg_color=C["soft"], text_color=C["muted"])
            self.eng_info.configure(text="")
            return
        b = self.read_bridge_state() or {}
        st = self.read_pid_state() or {}
        lines = self.pane_lines()
        rates, ages = b.get("rates", {}), b.get("ages", {})
        fresh = lambda k, a=1.5: ages.get(k) is not None and ages[k] < a
        ok, warn, bad = "#22c55e", "#f59e0b", "#ef4444"
        rp = self.route_proc()
        spd = b.get("speed_mph")
        bev = self.bev_pids()
        obst = b.get("bev_obstacle")
        rows = {
            "xsens": (ok if fresh("xsens") else bad,
                      f"velocity {rates.get('xsens', 0):g} Hz · position {rates.get('gps', 0):g} Hz"
                      + (f" · {spd:.1f} mph" if spd is not None and fresh("xsens") else "") if b else "no data"),
            "ouster": (ok if fresh("ouster") else warn,
                       f"imu {rates.get('ouster', 0):g} Hz" if fresh("ouster") else "no /ouster/imu yet"),
            "bev": (ok if bev and fresh("bev") else warn if bev else C["muted"],
                    (f"running (pid {bev[0]})" + (f" · path {'OBJECT IN PATH' if obst else 'clear'} "
                                                 f"{rates.get('bev', 0):g} Hz" if fresh("bev") else " · starting…")
                     + (" · window in the GUI" if self.bev_win is not None else ""))
                    if bev else "not running (it starts with ▶ Start road test)"),
            "car_serial": (ok if fresh("esp_telem") else bad,
                           f"ESP32 link OK · state {b.get('state')} · telemetry {rates.get('esp_telem', 0):g} Hz"
                           if fresh("esp_telem") else "no ESP32 telemetry (ignition ON? USB?)"),
            "speed_pid": (ok if st else bad,
                          (f"{st['mode'].upper()} · " + (f"target {st['target_mph']:g} mph" if st["mode"] == "pid" else
                           f"set accel {st['manual_accel_pct']:g} % / brake {st['manual_brake_pct']:g} %")
                           + f" · out accel {st['accel_out_pct']:g} % brake {st['brake_out_pct']:g} %"
                           + ("" if st.get("gps_ok") else " · NO GPS")) if st else "no status"),
            "ESP32 status": (ok if fresh("esp_status", 2.5) else bad,
                             b.get("esp_status") or "no /dbw/status"),
            "route_speed": (ok if rp else C["muted"],
                            f"following {os.path.basename(rp[1])}" + (f" · target {b['route_target']:g} mph"
                                                                       if b.get("route_target") is not None else "")
                            if rp else "idle (target is the typed one)"),
            "gui bridge": (ok if b else bad, (f"heartbeat 20 Hz · car_serial {'seen' if b.get('car_serial_seen') else 'NOT seen'}"
                                              f" · speed_pid {'reachable' if b.get('speed_pid_reachable') else 'NOT reachable'}")
                           if b else "not reporting (older session, or starting)"),
        }
        for key, (color, text) in rows.items():
            dot, summ, last = self.mon[key]
            dot.configure(text_color=color)
            summ.configure(text=text)
            ln = lines.get(key, "")
            last.configure(text=(ln[:150] + "…") if len(ln) > 150 else ln)
            low = ln.lower()                          # pane warnings -> message log (once per new text)
            if any(w in low for w in ("error", "warn", "exited", "override", "trip", "failed", "lost")):
                norm = re.sub(r"\[\d{9,}\.\d+\]", "", ln)
                if self.pane_seen.get(key) != norm:
                    self.pane_seen[key] = norm
                    self.msg(f"[{key}] {ln.strip()[:200]}", "warn")
        for seq, t, text in b.get("events", []):      # bridge events
            if seq > self.bridge_seq:
                self.bridge_seq = seq
                if not text.startswith("> "):         # replies to our own commands are logged already
                    self.msg(f"[bridge] {text}", "err" if "TRIP" in text else None)
        state = b.get("state")
        colors = {"DBW": ("#16a34a", "white"), "SAFE": (C["soft"], C["text"]), "TRIP": ("#dc2626", "white")}
        bg, fg = colors.get(state, (C["soft"], C["muted"]))
        self.state_badge.configure(text=state or "?", fg_color=bg, text_color=fg)
        self.eng_info.configure(text=("ENGAGED" if b.get("engaged") else "not engaged")
                                + (f"   ·   {spd:.1f} mph" if spd is not None else "")
                                + (f"   ·   driver brake {b['brake_pedal'] * 100:.0f} %"
                                   if b.get("brake_pedal") is not None else ""))

    def apply_settings(self):
        st = self.read_pid_state()
        if not st:
            messagebox.showinfo("Settings", "speed_pid is not reporting; start the road test first.")
            return
        sent = 0
        for cmd, (key, var, shown) in self.settings.items():
            txt = var.get().strip()
            try:
                val = float(txt)
            except ValueError:
                messagebox.showerror("Settings", f"{cmd}: '{txt}' is not a number.")
                return
            if key in st and abs(val - float(st[key])) > 1e-9:
                self.console_cmd(f"{cmd} {val:g}")
                self.settings[cmd][2] = None          # let the next status refresh the field
                sent += 1
        if not sent:
            self.msg("settings: nothing changed", "gui")

    def read_pid_state(self):
        """speed_pid.py's status file, or None if missing / older than 3 s."""
        try:
            with open(PID_STATE) as f:
                st = json.load(f)
            return st if time.time() - st.get("t", 0) < 3.0 else None
        except (OSError, ValueError):
            return None

    def show_mode(self, mode):
        if mode == self.mode_shown:
            return
        self.mode_shown = mode
        self.mode_seg.set(self.mode_names[mode])
        (self.man_frame if mode == "pid" else self.pid_frame).pack_forget()
        (self.pid_frame if mode == "pid" else self.man_frame).pack(fill="x", padx=14, pady=(0, 6), before=self.set_row)

    def route_proc(self):
        """(pid, csv) of a running route_speed.py, or None."""
        rc, out = sh(["pgrep", "-af", "route_speed.py"])
        for line in out.splitlines():
            parts = line.split()
            if len(parts) > 2 and "python" in parts[1] and parts[2].endswith("route_speed.py"):
                return parts[0], next((p for p in parts[3:] if p.endswith(".csv")), "?")
        return None

    def ctrl_tick(self, dbw):
        st = self.read_pid_state() if dbw else None
        if st:
            self.show_mode(st.get("mode", "pid"))
            out = f"pedals out: accel {st['accel_out_pct']:g} %  brake {st['brake_out_pct']:g} %"
            what = (f"target {st['target_mph']:g} mph" if st["mode"] == "pid" else
                    f"set: accel {st['manual_accel_pct']:g} %  brake {st['manual_brake_pct']:g} %")
            spd = "no GPS" if st.get("speed_mph") is None or not st.get("gps_ok") else f"speed {st['speed_mph']:.1f} mph"
            self.ctrl_state.configure(text=f"{'ENGAGED' if st['engaged'] else 'disengaged'}  ·  {what}  ·  {spd}  ·  {out}",
                                      text_color=C["text"] if st["engaged"] else C["muted"])
            self.man_note.configure(text=f"caps: accelerator {st['accel_max_pct']:g} %, brake {st['brake_max_pct']:g} %"
                                         "  (Settings: accel / brake cap)   ·   the accelerator rises in steps")
            for cmd, item in self.settings.items():          # show speed_pid's values unless being edited
                key, var, shown = item
                if key in st:
                    val = f"{st[key]:g}"
                    if var.get().strip() in ("", shown or "") and val != shown:
                        var.set(val)
                    item[2] = val
        else:
            self.ctrl_state.configure(text="speed_pid status: none -- road test not running, or started before "
                                           "this version (stop and start the road test)" if dbw else
                                           "road test not running", text_color=C["muted"])
        rp = self.route_proc() if dbw else None
        self.route_state.configure(text=f"route_speed running (route_speed pane): {os.path.basename(rp[1])}" if rp else
                                   "route_speed not running -- the target is the typed one")

    def console_cmd(self, cmd, quiet=False):
        """Send a console command (e, d, s 5, mode manual, ap 10, amax 20, ...) to the session's
        gui bridge (dbw_gui_bridge.py) in a thread; the reply goes to the message log. Sessions started
        before the bridge existed get it typed into their commands pane instead."""
        if not self.dbw_running():
            messagebox.showinfo("Road test", "The road test session is not running.")
            return False
        self.msg(f"> {cmd}", "gui")

        def work():
            try:
                reply = bridge_send(cmd)
                tag = "err" if ("REFUSED" in reply or "not reachable" in reply or "expected" in reply) else "good"
            except OSError:
                pane = self.commands_pane()
                if pane and sh(["tmux", "send-keys", "-t", pane, "C-u"])[0] == 0 and \
                        sh(["tmux", "send-keys", "-t", pane, "-l", cmd])[0] == 0 and \
                        sh(["tmux", "send-keys", "-t", pane, "Enter"])[0] == 0:
                    reply, tag = "typed into the commands pane (older session without the gui bridge)", "warn"
                else:
                    reply, tag = "gui bridge not reachable -- restart the road test", "err"
            self.root.after(0, lambda: self.msg(f"  {reply}", tag))
        threading.Thread(target=work, daemon=True).start()
        return True

    def pane_by_title(self, prefix):
        """pane id of the dbw session's pane whose title starts with `prefix` (numbers ignored)."""
        rc, out = sh(["tmux", "list-panes", "-s", "-t", SESSION, "-F", "#{pane_id}\t#{pane_title}"])
        for line in out.splitlines():
            pid, _, title = line.partition("\t")
            if re.sub(r"^\d+ ", "", title.strip()).startswith(prefix):
                return pid
        return None

    def route_pane(self):
        rc, out = sh(["tmux", "list-panes", "-s", "-t", SESSION, "-F", "#{pane_id} #{pane_title}"])
        for line in out.splitlines():
            pid, _, title = line.partition(" ")
            if "route_speed" in title:
                return pid
        return None

    def set_mode(self, mode):
        st = self.read_pid_state()
        if not self.dbw_running() or not st:
            self.mode_seg.set(self.mode_names[self.mode_shown])
            messagebox.showinfo("Control mode", "speed_pid is not reporting its state. Start the road test "
                                "(a session started before this version must be stopped and started again).")
            return
        if mode == st.get("mode"):
            self.show_mode(mode)
            return
        if st.get("engaged") and not messagebox.askyesno(
                "Change control mode while engaged?",
                f"Switching to {self.mode_names[mode]} sets the target speed to 0 and both manual pedals "
                "to 0: the car will slow down (PID brakes / manual coasts).\n\nSwitch now?",
                icon="warning", default="no"):
            self.mode_seg.set(self.mode_names[self.mode_shown])
            return
        if mode == "manual" and self.route_proc():
            self.stop_route()                      # route targets only make sense in PID mode
        if self.console_cmd(f"mode {mode}"):
            self.show_mode(mode)
        else:
            self.mode_seg.set(self.mode_names[self.mode_shown])

    def set_target(self):
        try:
            mph = float(self.target_var.get())
            assert 0.0 <= mph < 100.0
        except (ValueError, AssertionError):
            messagebox.showerror("Target speed", "Enter a speed in mph (0 or more).")
            return
        if self.route_proc():
            messagebox.showinfo("Target speed", "route_speed is running and sets the target. "
                                "Stop the route first to type a target.")
            return
        self.console_cmd(f"s {mph:g}")

    def pick_route(self):
        path = filedialog.askopenfilename(title="Route CSV (t_s, lat, lon, speed_mph)", initialdir=DBW_DIR,
                                          filetypes=[("Route CSV", "*.csv")])
        if path:
            self.route_csv_var.set(path)

    # ---- Create profile: a route CSV (t_s, lat, lon, speed_mph) from a recorded bag (export_route_csv.py)
    @staticmethod
    def route_for_bag(bag):
        """route_<bag time>.csv next to the bag, like route_2026_11_03-13_40_36.csv."""
        name = os.path.basename(os.path.normpath(bag))
        return os.path.join(os.path.dirname(os.path.normpath(bag)),
                            "route_" + (name[len("rosbag2_"):] if name.startswith("rosbag2_") else name) + ".csv")

    @staticmethod
    def recent_bags(n=15):
        """Newest bags in the run folders and in the road test folder, newest first; a bag still being
        written (changed in the last 15 s) is left out. -> [(bag, when, where, bytes)]"""
        bags = glob.glob(os.path.join(DATA_ROOT, "*", "ros", "rosbag2_*")) + glob.glob(os.path.join(DBW_DIR, "rosbag2_*"))
        out, now = [], time.time()
        for b in bags:
            files = [f for f in glob.glob(os.path.join(b, "*")) if os.path.isfile(f)]
            if not os.path.isdir(b) or not any(f.endswith((".mcap", ".db3")) for f in files):
                continue
            newest = max(os.path.getmtime(f) for f in files)
            if now - newest < 15:
                continue
            m = re.search(r"(\d{4})_(\d\d)_(\d\d)-(\d\d)_(\d\d)_(\d\d)", os.path.basename(b))
            when = (datetime.datetime(*map(int, m.groups())) if m else
                    datetime.datetime.fromtimestamp(min(os.path.getmtime(f) for f in files)))
            parent = os.path.dirname(b)
            where = (os.path.basename(os.path.dirname(parent)) if os.path.basename(parent) == "ros"
                     else os.path.basename(parent))
            out.append((b, when, where, sum(os.path.getsize(f) for f in files)))
        out.sort(key=lambda x: x[1], reverse=True)
        return out[:n]

    def profile_menu(self):
        """Create profile ▾: the recent bags; picking one makes its route and loads it."""
        if self.profile_job:
            messagebox.showinfo("Create profile", "A route is still being made from\n"
                                f"{os.path.basename(self.profile_job[1])}.")
            return
        menu = tk.Menu(self.root, tearoff=0, bg="#1e293b", fg="#e2e8f0", activebackground="#2563eb",
                       activeforeground="white", disabledforeground="#94a3b8", bd=0, relief="flat",
                       font=("DejaVu Sans Mono", 11))
        menu.add_command(label="Make a route from a recorded bag (Xsens GPS + speed):", state="disabled")
        menu.add_separator()
        bags = self.recent_bags()
        wn = max((len(os.path.basename(b)) for b, *_ in bags), default=0)
        ww = max((len(w) for _, _, w, _ in bags), default=0)
        for bag, when, where, size in bags:
            made = "  ✓ route made" if os.path.isfile(self.route_for_bag(bag)) else ""
            sz = f"{size / 1e9:.1f} GB" if size >= 1e9 else f"{size / 1e6:.0f} MB"
            menu.add_command(label=f"{when:%a %d %b %H:%M}   {os.path.basename(bag):<{wn}}   {where:<{ww}}   "
                                   f"{sz:>7}{made}",
                             command=lambda b=bag: self.make_profile(b))
        if not bags:
            menu.add_command(label="(no recorded bags found)", state="disabled")
        menu.add_separator()
        menu.add_command(label="Other bag folder…", command=self.pick_profile_bag)
        b = self.profile_btn
        menu.tk_popup(b.winfo_rootx(), b.winfo_rooty() + b.winfo_height() + 2)

    def pick_profile_bag(self):
        bag = filedialog.askdirectory(title="Bag folder (rosbag2_…)", initialdir=DATA_ROOT)
        if bag:
            self.make_profile(bag)

    def make_profile(self, bag):
        out = self.route_for_bag(bag)
        if os.path.isfile(out):
            self.load_profile(out, "already made")
            return
        if not os.path.isfile(ROUTE_EXPORT):
            messagebox.showerror("Create profile", f"Not found:\n{ROUTE_EXPORT}")
            return
        # rosbag2_py comes with ROS 2 (not in the GUI's venv); -P: don't import from the bag's folder
        cmd = ["bash", "-c", 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; exec python3 -P "$0" "$1" "$2"',
               ROUTE_EXPORT, bag, out]
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                    start_new_session=True)
        except OSError as e:
            messagebox.showerror("Create profile", str(e))
            return
        self.profile_job = (proc, bag, out)
        self.profile_btn.configure(text="Creating…", state="disabled")
        self.msg(f"create profile: making {os.path.basename(out)} from {os.path.basename(bag)}", "gui")
        self.root.after(300, self.profile_poll)

    def profile_poll(self):
        proc, bag, out = self.profile_job
        if proc.poll() is None:
            self.root.after(300, self.profile_poll)
            return
        self.profile_job = None
        self.profile_btn.configure(text="Create profile  ▾", state="normal")
        text = (proc.stdout.read() or "").strip()
        if proc.returncode == 0 and os.path.isfile(out):
            m = re.search(r"wrote (\d+) points \(([\d.]+) min\)", text)
            self.load_profile(out, f"made: {m.group(1)} points, {m.group(2)} min" if m else "made")
        else:
            last = "\n".join(text.splitlines()[-4:]) or f"exit code {proc.returncode}"
            self.msg(f"create profile: FAILED for {os.path.basename(bag)}: {last.splitlines()[-1]}", "err")
            messagebox.showerror("Create profile", f"Could not make a route from\n{bag}\n\n{last}")

    def load_profile(self, path, how):
        self.route_csv_var.set(path)
        self.msg(f"create profile: {os.path.basename(path)} loaded ({how}); ▶ Start route follows it", "good")
        self.msg(f"   in {os.path.dirname(path)}", "time")
        self.say(f"route profile loaded: {path}")

    def start_route(self):
        csv_path = self.route_csv_var.get().strip()
        if not os.path.isfile(csv_path):
            messagebox.showerror("Route", f"Route CSV not found:\n{csv_path or '(none)'}")
            return
        try:
            with open(csv_path) as f:
                head = f.readline().strip().split(",")
            assert {"lat", "lon", "speed_mph"} <= set(head)
        except (OSError, AssertionError):
            messagebox.showerror("Route", "This CSV has no lat, lon, speed_mph columns.\n"
                                 "Make one with: python3 -P export_route_csv.py <bag> route_x.csv")
            return
        try:
            scale, look = float(self.route_scale.get()), float(self.route_look.get())
            assert 0.0 < scale <= 2.0 and 0.0 <= look <= 30.0
        except (ValueError, AssertionError):
            messagebox.showerror("Route", "scale must be 0..2 and lookahead 0..30 s.")
            return
        st = self.read_pid_state()
        if st and st.get("mode") != "pid":
            messagebox.showinfo("Route", "Route speeds are targets for the PID: switch to PID speed control first.")
            return
        if not self.dbw_running():
            messagebox.showinfo("Route", "The road test session is not running.")
            return
        pane = self.route_pane()
        if not pane:
            messagebox.showerror("Route", "Could not find the route_speed pane.")
            return
        cmd = f"python3 route_speed.py '{csv_path}' --scale {scale:g} --lookahead-s {look:g}"
        sh(["tmux", "send-keys", "-t", pane, "C-c"])   # stop a route already running (target 0)
        self.root.after(1500, lambda: (sh(["tmux", "send-keys", "-t", pane, "C-u"]),
                                       sh(["tmux", "send-keys", "-t", pane, "-l", cmd]),
                                       sh(["tmux", "send-keys", "-t", pane, "Enter"])))
        self.say(f"route: starting {os.path.basename(csv_path)} (scale {scale:g}, lookahead {look:g} s) in the route_speed pane")

    def stop_route(self):
        pane = self.route_pane() if self.dbw_running() else None
        if pane and self.route_proc():
            sh(["tmux", "send-keys", "-t", pane, "C-c"])       # route_speed.py publishes target 0 on Ctrl-C
            self.say("route: stopped (target 0)")
        else:
            self.say("route: not running")

    def apply_pedal(self):
        try:
            pct = float(self.pedal_var.get())
            assert 0.0 <= pct <= 100.0
        except (ValueError, AssertionError):
            messagebox.showerror("Pedal position", "Enter a pedal position in % (0..100).")
            return
        st = self.read_pid_state()
        if not st or st.get("mode") != "manual":
            messagebox.showinfo("Pedal position", "Switch to Manual pedal positions first.")
            return
        accel = self.pedal_seg.get() == "Accelerator"
        cap = st["accel_max_pct"] if accel else st["brake_max_pct"]
        if pct > cap:
            messagebox.showinfo("Pedal position", f"{pct:g} % is above the {'accelerator' if accel else 'brake'} cap "
                                f"({cap:g} %); speed_pid will hold {cap:g} %. Raise the cap in the console "
                                f"({'amax' if accel else 'bmax'}) if you need more.")
        self.console_cmd(f"{'ap' if accel else 'bp'} {pct:g}")

    CCLOCK_MIN_UNIX = 1735689600     # 2025-01-01: an earlier comma clock is the boot default, not real time

    def cclock_check(self):
        """(thread) Read the comma's clock over ssh and compare it with this PC's (which NTP keeps right)."""
        t0 = time.time()
        rc, out = comma_ssh("date +%s.%N; timedatectl show -p NTPSynchronized --value 2>/dev/null", timeout=10)
        t1 = time.time()
        res = ("unreachable", None, None)
        if rc == 0:
            lines = out.split()
            try:
                ct = float(lines[0])
                res = ("ok", ct - (t0 + t1) / 2, len(lines) > 1 and lines[1] == "yes")
            except (ValueError, IndexError):
                res = ("error", None, out[:80])
        self.cclock_res = (res, ct if rc == 0 and res[0] == "ok" else None)

    def cclock_tick(self):
        """Comma clock pill (Road test > ROS bag recording): checks every 5 s until good, then every 30 s."""
        now = time.time()
        if self.cclock_job is not None and not self.cclock_job.is_alive():
            self.cclock_job = None
            (kind, delta, ntp), ct = self.cclock_res
            good = False
            if kind == "unreachable":
                self.set_pill(self.cclock_status, "fail", f"comma clock: comma not reachable ({COMMA_HOST})")
            elif kind == "error":
                self.set_pill(self.cclock_status, "fail", "comma clock: could not read it")
            elif ct < self.CCLOCK_MIN_UNIX:
                shown = datetime.datetime.fromtimestamp(ct).strftime("%Y-%m-%d")
                self.set_pill(self.cclock_status, "fail", f"comma clock NOT set (reads {shown}): wait")
            elif abs(delta) > 2:
                self.set_pill(self.cclock_status, "warn", f"comma clock off by {delta:+.1f} s: wait")
            else:
                good = True
                self.set_pill(self.cclock_status, "ok",
                              f"comma clock synced ({delta:+.1f} s)" + ("" if ntp else " · NTP not confirmed"))
            if good != getattr(self, "cclock_good", None):
                if good:
                    self.msg("comma clock is synced: OK to start the ROS bag", "gui")
                elif getattr(self, "cclock_good", None):
                    self.msg("comma clock is no longer good; check the comma before recording", "warn")
                self.cclock_good = good
            self.cclock_next = now + (30 if good else 5)
        if self.cclock_job is None and now >= self.cclock_next:
            self.cclock_job = threading.Thread(target=self.cclock_check, daemon=True)
            self.cclock_job.start()

    def road_tick(self, dbw):
        self.cclock_tick()
        self.ctrl_tick(dbw)
        self.monitor_tick(dbw)
        if dbw:
            self.set_pill(self.road_pill, "ok", f"session '{SESSION}' running in the background")
        elif self.road_starting and time.time() - self.road_starting < 30:
            self.set_pill(self.road_pill, "busy", "starting road_test.sh…")
        else:
            self.road_starting = 0
            self.set_pill(self.road_pill, "idle", "not running")

    def start_road_test(self):
        """Start road_test.sh in the background (tmux session, no terminal)."""
        if self.dbw_running():
            self.msg("road test is already running", "warn")
            return
        script = os.path.join(DBW_DIR, "road_test.sh")
        if not os.path.exists(script):
            messagebox.showerror("Road test", f"not found: {script}")
            return
        env = dict(os.environ, BEV_SH=BEV_SH, BEV_OPTS="--display-bev" if self.bev_only.get() else "")
        subprocess.Popen([script, "start"], cwd=DBW_DIR, env=env, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)
        self.road_starting = time.time()
        self.msg("starting road_test.sh in the background (Xsens, Ouster, BEV, car_serial, speed_pid, gui bridge); "
                 "it never engages by itself", "gui")
        self.say("road test: starting in the background")

    # BEV view: run_bev.sh's OpenCV window, moved into bev_host (Road test > BEV view tab) as soon as it
    # opens (never floats) and sized to fill it
    def bev_tick(self, pids=None):
        pids = self.bev_pids() if pids is None else pids
        x = self.get_x11() if pids or self.bev_win is not None else None
        if self.bev_win is not None and (not pids or not x or not x.alive(self.bev_win)
                                         or x.parent_id(self.bev_win) != self.bev_host.winfo_id()):
            self.bev_win = None
        if pids and self.bev_win is None and x:
            import x11embed
            w = x.find(x11embed.BEV_TITLES)
            if w is not None:
                self.root.update_idletasks()
                try:
                    bw, bh = x.size(w)                    # the BEV opens at its picture's size
                    self.bev_aspect = bw / bh if bw > 50 and bh > 50 else 1384 / 300
                except Exception:
                    self.bev_aspect = 1384 / 300
                if x.embed(w, self.bev_host.winfo_id()):
                    self.bev_win = w
                    self.fit_bev()
                    self.say("BEV window shown in the GUI (Road test > BEV view)")
                else:
                    self.say("BEV window could not be moved into the GUI (window manager kept it)")
        if self.bev_win is not None:
            self.bev_msg.place_forget()
            self.fit_bev()
        else:
            self.bev_msg.configure(text="The BEV is starting; its window appears here when it opens…" if pids else
                                   "The BEV is not running.\n\nIt starts with the road test (▶ Start road test).")
            self.bev_msg.place(relx=0.5, rely=0.5, anchor="center")
        if self.right_shown == "bev":
            self.bev_state.configure(text=f"● running (pid {pids[0]})" if pids else "● not running",
                                     text_color="#22c55e" if pids else C["muted"])

    def fit_bev(self):
        """Make the BEV window as big as the BEV view allows, in the shape of its picture, centred (the BEV
        scales its picture to its window)."""
        if self.bev_win is None or not self.x11:
            return
        W, H = self.bev_host.winfo_width(), self.bev_host.winfo_height()
        if W < 20 or H < 20:
            return
        a = getattr(self, "bev_aspect", 1384 / 300)
        w, h = (W, round(W / a)) if W / H < a else (round(H * a), H)
        try:
            cw, ch = self.x11.size(self.bev_win)
        except Exception:
            return
        if abs(cw - w) > 1 or abs(ch - h) > 1:
            self.x11.fit(self.bev_win, (W - w) / 2, (H - h) / 2, w, h)

    def release_windows(self):
        """Before the GUI closes: hand the BEV window back to the desktop (else X destroys it)."""
        if self.bev_win is not None and self.x11:
            self.x11.release(self.bev_win)
            self.bev_win = None

    # ------------------------------------------------------------------ road test
    def dbw_running(self):
        return sh(["tmux", "has-session", "-t", SESSION])[0] == 0

    def open_road_test(self):
        script = os.path.join(DBW_DIR, "road_test.sh")
        if not os.path.exists(script):
            messagebox.showerror("Road test", f"not found: {script}")
            return
        inner = f"cd '{DBW_DIR}' && ./road_test.sh; echo; echo '(tmux detached or closed -- this window can be closed)'; exec bash"
        for term in (["gnome-terminal", "--title", "DBW road test", "--maximize", "--", "bash", "-c", inner],
                     ["xterm", "-T", "DBW road test", "-maximized", "-e", "bash", "-c", inner]):
            if shutil.which(term[0]):
                subprocess.Popen(term, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                 start_new_session=True)
                self.say("road test: " + ("attached to the running session" if self.dbw_running()
                                          else "starting road_test.sh") + " in a terminal window")
                return
        messagebox.showerror("Road test", "no terminal program found (gnome-terminal / xterm)")

    def commands_pane(self):
        rc, out = sh(["tmux", "list-panes", "-s", "-t", SESSION, "-F", "#{pane_id} #{pane_title}"])
        for line in out.splitlines():
            pid, _, title = line.partition(" ")
            if title.strip() in ("commands", "7 commands"):     # console pane ("7 commands": sessions from 12-13..12-15)
                return pid
        return None

    def disengage(self, _event=None):
        if not self.dbw_running():
            self.msg("DISENGAGE: no road test session is running", "warn")
            return
        self.msg("> d   (DISENGAGE)", "gui")

        def work():
            try:
                reply, tag = bridge_send("d"), "good"
            except OSError:
                pane = self.commands_pane()           # older session: its console pane
                if pane and sh(["tmux", "send-keys", "-t", pane, "C-u", "d", "Enter"])[0] == 0:
                    reply, tag = "DISENGAGE typed into the commands pane", "warn"
                else:                                 # last resort: a one-shot ROS publish (slower)
                    subprocess.Popen(["bash", "-c", "source /opt/ros/jazzy/setup.bash && "
                                      "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic pub --once -w 1 "
                                      "/dbw/engage std_msgs/msg/Bool '{data: false}'"],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
                    reply, tag = "gui bridge not reachable: sent /dbw/engage false with ros2 topic pub -- " \
                                 "PRESS THE BRAKE if the car does not disengage", "err"
            self.root.after(0, lambda: (self.msg(f"  {reply}", tag), self.say(f"DISENGAGE: {reply}")))
        threading.Thread(target=work, daemon=True).start()

    def engage(self):
        if not self.dbw_running():
            messagebox.showinfo("Engage", "The road test session is not running.")
            return
        bst, st = self.read_bridge_state(), self.read_pid_state()
        if not bst or not st:
            messagebox.showerror("Engage", "The gui bridge or speed_pid is not reporting. Wait until the "
                                 "monitor shows them green, or restart the road test.")
            return
        what = (f"PID speed control, target {st['target_mph']:g} mph" if st["mode"] == "pid" else
                f"manual pedals: accelerator {st['manual_accel_pct']:g} %, brake {st['manual_brake_pct']:g} %")
        route = self.route_proc()
        # no confirmation dialog (asked for 2026-12-16): engage at once and log what it engages with
        self.msg(f"ENGAGE: {what}" + (f", route {os.path.basename(route[1])} sets the target" if route else "") +
                 " (brake pedal, F12 or DISENGAGE drops it)", "warn")
        self.console_cmd("e")

    def close_road_test(self):
        if not self.dbw_running():
            messagebox.showinfo("Close session", "No road test session is running.")
            return
        if not messagebox.askyesno(
                "Close the road test session?",
                "This closes the whole tmux session 'dbw' (road_test.sh kill): Xsens and Ouster drivers, the BEV, "
                "car_serial.py, speed_pid.py and the console all stop.\n\n"
                "Only do this with the car STOPPED, in PARK and DBW DISENGAGED.\n"
                "(Best practice: Ctrl-C speed_pid, car_serial, xsens and ouster in their panes first.)\n\n"
                "Close it now?", icon="warning", default="no"):
            return
        rc, out = sh(["tmux", "kill-session", "-t", SESSION], timeout=10)   # = road_test.sh kill
        self.say("road test session closed" if rc == 0 else f"closing the session failed ({rc})")

    # ------------------------------------------------------------------ BEV
    def bev_pids(self):
        return pgrep(BEV_PATTERN)

    def start_bev(self):
        if self.bev_pids():
            messagebox.showinfo("BEV", "The BEV is already running.")
            return
        opts = ["--display-bev"] if self.bev_only.get() else []
        pane = self.pane_by_title("bev") if self.dbw_running() else None
        if pane:                                   # road test running: its BEV pane, like the other sensors
            line = f"'{BEV_SH}' {' '.join(opts)}".strip()
            sh(["tmux", "send-keys", "-t", pane, "C-u"])
            sh(["tmux", "send-keys", "-t", pane, "-l", line])
            sh(["tmux", "send-keys", "-t", pane, "Enter"])
            self.say("BEV: starting in the road test session (bev cameras pane)")
            return
        cmd = [BEV_SH] + opts
        self.bev_job = self.start_job("bev", cmd, cwd=os.path.dirname(BEV_SH),
                                      env={"DISPLAY": os.environ.get("DISPLAY", ":1")})

    def stop_bev(self):
        pids = self.bev_pids()
        if not pids:
            self.say("BEV is not running")
            return
        if self.record_running() and not messagebox.askyesno(
                "Stop BEV?", "Recording is running: the bag will have no camera images after this. Stop the BEV?"):
            return
        for pid in pids:
            try:
                os.kill(pid, signal.SIGINT)    # like q/Esc: closes the cameras cleanly
            except ProcessLookupError:
                pass
        self.say("BEV: stop requested")
        self.root.after(8000, self._bev_force_stop, pids)

    def _bev_force_stop(self, pids):
        for pid in pids:
            if os.path.exists(f"/proc/{pid}"):
                try:
                    os.kill(pid, signal.SIGTERM)
                    self.say(f"BEV pid {pid} did not stop on Ctrl-C; sent SIGTERM")
                except ProcessLookupError:
                    pass

    # ------------------------------------------------------------------ recording
    def record_pids(self):
        return pgrep(RECORD_PATTERN)

    def record_running(self):
        return bool(self.record_pids())

    def start_recording(self):
        run = self.run_path()
        if not run:
            return
        if self.record_running():
            messagebox.showinfo("Recording", "A ros2 bag recording is already running.")
            return
        missing = []
        if not self.dbw_running():
            missing.append("the road test (DBW, Xsens, speed_pid)")
        if not self.bev_pids():
            missing.append("the BEV (camera images)")
        if missing and not messagebox.askyesno(
                "Start recording?", "Not running: " + " and ".join(missing) +
                ".\nTheir topics will be missing from the bag until they start.\n\nRecord anyway?"):
            return
        os.makedirs(os.path.join(run, "ros"), exist_ok=True)
        bag = os.path.join(run, "ros", "rosbag2_" + datetime.datetime.now().strftime("%Y_%m_%d-%H_%M_%S"))
        self.record_job = self.start_job("record", [os.path.join(DBW_DIR, "record_bag.sh"), "-o", bag], run=run)
        if self.record_job:
            self.record_job.bag = bag

    def stop_recording(self):
        pids = self.record_pids()
        if not pids:
            self.say("no recording is running")
            return
        for pid in pids:
            try:
                os.kill(pid, signal.SIGINT)    # ros2 bag record closes the bag on Ctrl-C
            except ProcessLookupError:
                pass
        self.say("recording: stop requested (the bag is being closed)")

    def record_text(self):
        pids = self.record_pids()
        if not pids:
            return "not recording", "idle"
        job = self.record_job if self.record_job and self.record_job.running() else None
        if not job:
            return f"REC  (started outside the GUI, pid {pids[0]})", "rec"
        el = int(time.time() - job.started)
        try:
            with open(job.log_path, errors="replace") as f:
                subs = len(set(re.findall(r"Subscribed to topic '([^']+)'", f.read())))
        except OSError:
            subs = 0
        size = du_mb(job.bag) if os.path.isdir(job.bag) else 0
        return (f"REC  {el // 60:02d}:{el % 60:02d}  ·  {size:.0f} MB  ·  {subs}/{N_RECORD_TOPICS} topics",
                "rec")

    # ------------------------------------------------------------------ collect
    def import_latest_leafspy(self):
        """Import the newest LeafSpy log (Log_*.csv with an 'epoch time' column) from ~/Downloads."""
        run = self.run_path()
        if not run:
            return
        dl = os.path.join(HOME, "Downloads")
        logs = []
        for p in glob.glob(os.path.join(dl, "*.csv")):
            if p.lower().endswith("hz.csv"):
                continue
            try:
                with open(p, errors="replace") as fh:
                    head = fh.readline()
            except OSError:
                continue
            if "epoch time" in head and "SOC" in head:         # LeafSpy Pro log header
                logs.append(p)
        if not logs:
            messagebox.showerror("LeafSpy", f"No LeafSpy log (CSV with an 'epoch time' column) in {dl}.")
            return
        src = max(logs, key=os.path.getmtime)
        mtime = os.path.getmtime(src)
        age_h = (time.time() - mtime) / 3600
        when = datetime.datetime.fromtimestamp(mtime).strftime("%Y-%m-%d %H:%M")
        msg = (f"{os.path.basename(src)}\n\nsaved {when}  ·  {os.path.getsize(src) / 1e6:.2f} MB"
               + (f"\n\nNote: this file is {age_h:.0f} hours old. Is it from this drive?" if age_h > 12 else "")
               + f"\n\nCopy it into run {os.path.basename(run)}?")
        if not messagebox.askyesno("Import latest LeafSpy log", msg):
            return
        self.import_leafspy(src)

    def import_leafspy(self, src=None):
        run = self.run_path()
        if not run:
            return
        if not src:
            src = filedialog.askopenfilename(title="LeafSpy log (CSV)", initialdir=os.path.join(HOME, "Downloads"),
                                             filetypes=[("CSV", "*.csv"), ("all", "*")])
        if not src:
            return
        dest_dir = os.path.join(run, "leafspy")
        os.makedirs(dest_dir, exist_ok=True)
        old = [p for p in glob.glob(os.path.join(dest_dir, "*.csv"))
               if not p.endswith("hz.csv") and os.path.basename(p) != os.path.basename(src)]
        if old:
            if not messagebox.askyesno(
                    "Replace LeafSpy log?",
                    "This run already has " + ", ".join(os.path.basename(p) for p in old) +
                    " (one raw log per run). Remove it and its 20 Hz file from the run folder?"):
                return
            for p in old:
                os.remove(p)
                z = os.path.splitext(p)[0] + "_20hz.csv"
                if os.path.exists(z):
                    os.remove(z)
        shutil.copy2(src, dest_dir)
        self.say(f"LeafSpy: copied {src} -> {dest_dir}/")
        self.update_run_status()

    def route_id(self, need_dongle=False):
        r = self.route_var.get().strip()
        if not r:
            return ""
        if not ROUTE_RE.match(r) or (need_dongle and not re.match(r"^[0-9a-fA-F]{16}[/|]", r)):
            messagebox.showerror("Route ID", "Expected e.g. 2d316dc7e5754b05/00000003--abd4d49a2a "
                                 "(optionally /1 or /1:3).")
            return None
        return r

    def fetch_comma(self):
        run = self.run_path()
        r = self.route_id(need_dongle=True) if run else None
        if not run or r is None:
            return
        if not r:
            messagebox.showwarning("Route ID", "Enter the full route ID (dongle/route) first.")
            return
        cmd = ["python3", "-u", os.path.join(CODE, "comma", "fetch_route.py"), run, r]
        if not self.driver_cam.get():
            cmd.append("--no-driver")
        self.start_job("comma_download", cmd, run=run)

    # ------------------------------------------------------------------ processing
    def start_processing(self):
        run = self.run_path()
        if not run:
            return
        if self.proc_job and self.proc_job.running():
            messagebox.showinfo("Processing", "Processing is already running.")
            return
        r = self.route_id()
        if r is None:
            return
        steps = []
        if self.do["ros"].get():
            steps.append(("ros_20hz", [os.path.join(CODE, "ros", "run_ros.sh"), run]))
        if self.do["leafspy"].get():
            steps.append(("leafspy_20hz", ["python3", "-u", os.path.join(CODE, "leafspy", "leafspy_extract.py"),
                                           "--run", run]))
        if self.do["comma"].get():
            steps.append(("comma_20hz", [os.path.join(CODE, "comma", "run_comma.sh"), run] + ([r] if r else [])))
        if self.do["merge"].get():
            steps.append(("merge", ["python3", "-u", os.path.join(CODE, "merge", "merge_20hz.py"), "--run", run]))
        if not steps:
            return
        if (self.dbw_running() or self.record_running()) and not messagebox.askyesno(
                "Process now?", "The road test or a recording is running. Processing uses a lot of CPU "
                "and disk. Process anyway?"):
            return
        self.proc_queue = steps
        self.proc_failed = False
        self.proc_run = run
        self.next_step()

    def next_step(self):
        if not self.proc_queue:
            self.proc_job = None
            return
        name, cmd = self.proc_queue.pop(0)
        self.proc_job = self.start_job(name, cmd, run=self.proc_run, env={"PYTHONUNBUFFERED": "1"})
        if not self.proc_job:
            self.proc_queue = []

    def stop_processing(self):
        self.proc_queue = []
        if self.proc_job and self.proc_job.running():
            self.proc_job.signal(signal.SIGINT)
            self.root.after(5000, lambda j=self.proc_job: j.running() and j.signal(signal.SIGTERM))
            self.say(f"[{self.proc_job.name}] stop requested")

    def proc_tick(self):
        job = self.proc_job
        if not job:
            return
        if job.running():
            self.set_pill(self.proc_status, "busy", f"running {job.name}  ({int(time.time() - job.started)} s)"
                          + (f"  →  {', '.join(n for n, _ in self.proc_queue)}" if self.proc_queue else ""))
            if not getattr(self, "_prog_on", False):
                self.progress.configure(mode="indeterminate")
                self.progress.start()
                self._prog_on = True
            return
        self.progress.stop()
        self.progress.configure(mode="determinate")
        self.progress.set(0)
        self._prog_on = False
        rc = job.proc.returncode
        if rc != 0:
            self.set_pill(self.proc_status, "fail",
                          f"FAILED: {job.name} (exit {rc}) – see log; remaining steps skipped")
            self.proc_queue = []
            self.proc_job = None
        elif self.proc_queue:
            self.next_step()
        else:
            self.set_pill(self.proc_status, "ok", f"done  {datetime.datetime.now():%H:%M:%S}")
            self.proc_job = None
        self.update_run_status()

    # ------------------------------------------------------------------ loop / close
    def tick(self):
        try:
            self.tail_jobs()
            self.clock.configure(text=datetime.datetime.now().strftime("%a %d %b   %H:%M:%S"))
            dbw = self.dbw_running()
            bev = self.bev_pids()
            self.road_tick(dbw)
            self.bev_tick(bev)
            text, state = self.record_text()
            self.set_pill(self.road_rec_status, state, text)
            run = self.run_var.get()
            self.road_rec_dest.configure(text=f"→ {run}/ros/   (run folder: Data control page)" if run else
                                         "pick or create a run folder on the Data control page first")
            self.proc_tick()
            self._n = getattr(self, "_n", 0) + 1
            if self._n % 10 == 0:
                self.update_run_status()
        finally:
            self.root.after(1000, self.tick)

    def on_close(self):
        if self.record_job and self.record_job.running():
            ans = messagebox.askyesnocancel(
                "Recording is running", "Stop the recording before closing?\n\n"
                "Yes = stop it   No = keep recording in the background   Cancel = keep the window")
            if ans is None:
                return
            if ans:
                self.stop_recording()
        if self.proc_job and self.proc_job.running():
            if not messagebox.askyesno("Processing is running",
                                       "Processing keeps running in the background. Close the window?"):
                return
        self.release_windows()
        self.root.destroy()


def main():
    root = ctk.CTk(className="inspire-av-data-logger")   # matches StartupWMClass in the .desktop file
    app = App(root)

    def on_signal(*_):                  # SIGTERM / SIGINT: give the BEV window back, then close (no questions)
        app.release_windows()
        root.destroy()
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    root.mainloop()


if __name__ == "__main__":
    main()
