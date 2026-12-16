"""Screenshots of the AV logger for the user manual, taken on the virtual display :77.

The Road test tab is shown with EXAMPLE values: the GUI's status readers are replaced by stubs, so
nothing talks to the car, tmux or ROS. No buttons that start anything are pressed.
"""
import json
import os
import sys
import time

sys.path.insert(0, "/home/INSPIRE/data_acquisition/code/gui")
import customtkinter as ctk  # noqa: E402
from PIL import Image, ImageGrab, ImageTk  # noqa: E402

import acquisition_gui as g  # noqa: E402

g.SESSION = "dbw"      # shown in the status text only; every tmux / ROS reader is stubbed below
ROUTE = os.path.expanduser("~/Downloads/PS5_Serial/route_2026_11_03-13_40_36.csv")

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "shots")
os.makedirs(OUT, exist_ok=True)
RUN = "2026-12-12_01-09_road_test"
RUNDIR = os.path.expanduser(f"~/data_acquisition/data/{RUN}")
BOXES = {}

root = ctk.CTk()
app = g.App(root)
log = lambda *a: print(*a, flush=True)


def fit():
    root.geometry("1920x1200+0+0")


def box(w):
    return [w.winfo_rootx(), w.winfo_rooty(), w.winfo_width(), w.winfo_height()]


def shot(name, widget=None, marks=None, pad=0):
    """Save the whole window (or one widget) and the boxes of `marks` relative to the image."""
    root.update()
    full = ImageGrab.grab(xdisplay=":77")
    if widget is None:
        x, y, w, h = 0, 0, root.winfo_width(), root.winfo_height()
    else:
        x, y, w, h = box(widget)
        x, y, w, h = x - pad, y - pad, w + 2 * pad, h + 2 * pad
    full.crop((x, y, x + w, y + h)).save(os.path.join(OUT, name + ".png"))
    BOXES[name] = {"size": [w, h], "marks": {}}
    for k, m in (marks or {}).items():
        mx, my, mw, mh = box(m)
        BOXES[name]["marks"][k] = [mx - x, my - y, mw, mh]
    log("shot", name, (w, h), list((marks or {}).keys()))


def find(w, cls=None, text=None):
    out = []
    for c in w.winfo_children():
        ok = (cls is None or isinstance(c, cls))
        if ok and text is not None:
            try:
                ok = str(c.cget("text")).strip() == text
            except Exception:
                ok = False
        if ok:
            out.append(c)
        out += find(c, cls, text)
    return out


def one(w, cls=None, text=None):
    r = find(w, cls, text)
    if not r:
        raise LookupError(f"{cls} {text!r}")
    return r[0]


# ---------------------------------------------------------------- example road test state
EX = {"on": False, "mode": "pid", "engaged": True, "route": True, "rec": True}


def ex_bridge():
    if not EX["on"]:
        return None
    eng = EX["engaged"]
    return {"t": time.time(), "state": "DBW" if eng else "SAFE", "engaged": eng,
            "speed_mph": 14.8 if eng else 0.0, "brake_pedal": 0.0,
            "rates": {"xsens": 100, "gps": 10, "ouster": 100, "bev": 10, "esp_telem": 20},
            "ages": {"xsens": 0.01, "gps": 0.05, "ouster": 0.01, "bev": 0.1, "esp_telem": 0.05, "esp_status": 0.4,
                     "route": 0.2, "route_raw": 0.1},
            "route_raw_target": 15.0 if EX["route"] else None, "speed_hist": [],
            "esp_status": (f"{'DBW' if eng else 'SAFE'} · host OK · ang -1.8° · acc {0.12 if eng else 0:.2f} "
                           f"brk 0.00 · relays {'on' if eng else 'off'} · CAN 11 ms"),
            "bev_obstacle": False, "route_target": 15.0 if EX["route"] else None,
            "car_serial_seen": True, "speed_pid_reachable": True, "events": []}


def ex_pid():
    if not EX["on"]:
        return None
    man = EX["mode"] == "manual"
    eng = EX["engaged"]
    return {"t": time.time(), "pid": 4242, "mode": EX["mode"], "engaged": eng, "gps_ok": True,
            "target_mph": 15.0, "speed_mph": 14.8 if eng else 0.0,
            "manual_accel_pct": 10.0 if man else 0.0, "manual_brake_pct": 0.0,
            "accel_max_pct": 20.0, "brake_max_pct": 30.0, "accel_rate": 0.06, "accel_step": 0.03,
            "accel_hold_s": 1.0, "p_gain": 0.02, "i_gain": 0.02,
            "accel_out_pct": (10.0 if man else 12.0) if eng else 0.0, "brake_out_pct": 0.0}


def ex_lines():
    if not EX["on"]:
        return {}
    return {"xsens": "[xsens_mti_node]: publishing /filter/velocity 100 Hz, /gnss 10 Hz",
            "ouster": "[os_driver]: imu 100 Hz · lidar 1024x10",
            "bev": "frame 18234 · 9.8 FPS · path clear",
            "car_serial": "[car_serial] tx 20 Hz · telemetry 20 Hz · state DBW",
            "speed_pid": "[speed_pid] v=14.8 mph  target=15.0  accel=12.0 %  brake=0.0 %",
            "ESP32 status": "STATUS st=DBW host=OK ang=-1.8 acc=0.12 brk=0.00 relays=on can_age=11 bad=0",
            "route_speed": "[route_speed] waypoint 112/864 · target 15.0 mph",
            "gui bridge": "gui bridge: listening on /tmp/dbw_bridge.sock"}


real = {k: getattr(app, k) for k in ("dbw_running", "bev_pids", "record_pids", "record_text",
                                     "read_bridge_state", "read_pid_state", "pane_lines", "route_proc", "bev_tick")}
app.dbw_running = lambda: EX["on"]
app.bev_pids = lambda: [31337] if EX["on"] else []
app.record_pids = lambda: [5150] if EX["on"] and EX["rec"] else []
app.record_text = lambda: (("REC  12:34  ·  1846 MB  ·  24/24 topics", "rec") if EX["on"] and EX["rec"]
                           else ("not recording", "idle"))
app.read_bridge_state = ex_bridge
app.read_pid_state = ex_pid
app.pane_lines = ex_lines
app.route_proc = lambda: ((4343, ROUTE) if EX["on"] and EX["route"] else None)
app.bev_tick = lambda pids=None: None        # the BEV view is staged by hand below

STEPS = []
LAST = ["."]


def step(ms=600):
    def deco(f):
        STEPS.append((f, ms))
        return f
    return deco


@step(2500)
def s_start():
    fit()
    vals = list(app.run_combo.cget("values"))
    if RUN in vals:
        app.run_var.set(RUN)
        app.update_run_status()
    app.route_var.set("2d316dc7e5754b05/0000006f--32629058f9")
    app.target_var.set("15")
    app.route_csv_var.set(ROUTE)
    for line in ("[merge] $ python3 -u merge_20hz.py --run 2026-12-12_01-09_road_test",
                 "[merge] ros        1007 rows  07:11:09.24 -> 07:11:59.55 UTC",
                 "[merge] comma      1164 rows  07:10:49.80 -> 07:11:47.95 UTC",
                 "[merge] leafspy    5288 rows  06:25:27.75 -> 07:12:40.40 UTC",
                 "[merge] window   07:11:09.24 (start of ros) -> 07:11:47.95 (end of comma) UTC, 38.70 s",
                 "[merge] wrote merged_data_20hz.csv",
                 "[merge]   775 rows x 224 cols (1 + 46 + 57 + 120)",
                 "[merge] finished OK"):
        app.say(line)


@step(800)
def s_controls():
    page = app.sub_pages["controls"]
    cards = sorted([c for c in page.winfo_children() if c.winfo_ismapped()], key=lambda c: c.winfo_y())
    hdr = app.header
    switch = find(hdr, ctk.CTkSwitch)
    marks = {"tabs": app.tabs, "subtabs": app.subtabs}
    if switch:
        marks["theme"] = switch[0]
    for i, c in enumerate(cards):
        marks[f"card{i}"] = c
    shot("01_main_data_control", marks=marks)
    shot("02_header", widget=hdr, marks=marks)
    names = ["run", "drive", "download", "process", "log"]
    for i, c in enumerate(cards[:5]):
        sub = {}
        if i == 0:
            sub = {"combo": app.run_combo, "new": one(c, ctk.CTkButton, "＋  New run"),
                   "open": one(c, ctk.CTkButton, "Open folder"), "refresh": one(c, ctk.CTkButton, "⟳  Refresh"),
                   "tiles": app.tiles["ros"][0].master.master.master}
        elif i == 1:
            sub = {"btn": one(c, ctk.CTkButton, "road_test")}
        elif i == 2:
            sub = {"latest": one(c, ctk.CTkButton, "⬇  Latest from Downloads"),
                   "choose": one(c, ctk.CTkButton, "Choose CSV…"),
                   "route": one(c, ctk.CTkEntry),
                   "fetch": one(c, ctk.CTkButton, "⬇  Download from comma connect"),
                   "driver": one(c, ctk.CTkSwitch)}
        elif i == 3:
            sub = {"steps": one(c, ctk.CTkCheckBox).master, "run": one(c, ctk.CTkButton, "▶  Run selected"),
                   "stop": one(c, ctk.CTkButton, "■  Stop"), "status": app.proc_status, "bar": app.progress}
        shot(f"03_card_{names[i]}", widget=c, marks=sub, pad=4)


@step(1000)
def s_road_idle():
    EX["on"] = False
    app.show_subtab("road")
    app.road_tick(False)


@step(800)
def s_road_idle_shot():
    shot("10_road_idle")


@step(1500)
def s_road_running():
    EX.update(on=True, mode="pid", engaged=True, route=True, rec=True)
    app.road_log.configure(state="normal")
    app.road_log.delete("1.0", "end")
    app.road_log.configure(state="disabled")
    for text, tag in (("road test: starting in the background", "gui"),
                      ("road test running -- engage when ready; it never engages by itself", "gui"),
                      ("[bridge] car_serial seen · speed_pid reachable", None),
                      ("create profile: route_2026_11_03-13_40_36.csv loaded (already made); "
                       "▶ Start route follows it", "good"),
                      ("ENGAGE: PID speed control, target 15 mph (brake pedal, F12 or DISENGAGE drops it)", "warn"),
                      ("> e", "gui"), ("  engage sent (ESP32 state SAFE -> DBW)", "good"),
                      ("[bridge] ESP32 state SAFE -> DBW", None),
                      ("> start route route_2026_11_03-13_40_36.csv", "gui"),
                      ("  route_speed started", "good"),
                      ("> amax 20", "gui"), ("  accel_max_pct = 20", "good")):
        app.msg(text, tag)
    app.tick()


@step(1200)
def s_road_running_shot():
    ctl = app.road_pill.master.master
    rec = app.road_rec_status.master.master
    dbw = app.state_badge.master.master
    monl = app.mon["xsens"][0].master.master
    monr = app.road_log.master
    marks = {"ctl": ctl, "rec": rec, "dbw": dbw, "mon": monl, "msgs": monr}
    shot("11_road_running", marks=marks)
    bar = app.road_pill.master
    shot("12_block_control", widget=ctl, pad=2, marks={
        "start": one(bar, ctk.CTkButton, "▶  Start road test"), "stop": one(bar, ctk.CTkButton, "■  Stop road test"),
        "term": one(bar, ctk.CTkButton, "Terminal view (debug)"),
        "dis": one(bar, ctk.CTkButton, "⏻  DISENGAGE  (F12)"), "pill": app.road_pill})
    rrow = app.road_rec_status.master
    shot("13_block_rosbag", widget=rec, pad=2, marks={
        "rec": one(rrow, ctk.CTkButton, "●  Record"), "stop": one(rrow, ctk.CTkButton, "■  Stop"),
        "status": app.road_rec_status, "dest": app.road_rec_dest})
    eng = app.state_badge.master
    shot("14_block_dbw_pid", widget=dbw, pad=2, marks={
        "badge": app.state_badge, "engage": one(eng, ctk.CTkButton, "▶  ENGAGE"), "info": app.eng_info,
        "mode": app.mode_seg, "pid": app.pid_frame, "profile": app.profile_btn, "settings": app.set_row,
        "state": app.ctrl_state})
    shot("16_block_monitor", widget=monl, pad=2, marks={"viewbev": one(monl, ctk.CTkButton, "View BEV")})
    shot("17_block_messages", widget=monr, pad=2, marks={"tabs": app.right_seg})


@step(1000)
def s_profile_menu():
    app.profile_menu()                 # posts the list of recent bags under the button (nothing is made)


@step(800)
def s_profile_menu_shot():
    import tkinter as tk
    menus = [w for w in root.winfo_children() if isinstance(w, tk.Menu) and w.winfo_ismapped()]
    if not menus:
        log("no Create profile menu")
        return
    m = menus[-1]
    m.activate("none")                 # no row highlighted by the (virtual) mouse pointer
    root.update()
    b = app.profile_btn
    row = b.master
    full = ImageGrab.grab(xdisplay=":77")
    x0 = min(row.winfo_rootx() + row.winfo_width() // 2, m.winfo_rootx()) - 6
    y0 = b.winfo_rooty() - 8
    x1 = max(m.winfo_rootx() + m.winfo_width(), b.winfo_rootx() + b.winfo_width()) + 6
    y1 = m.winfo_rooty() + m.winfo_height() + 6
    full.crop((x0, y0, x1, y1)).save(os.path.join(OUT, "26_create_profile.png"))
    BOXES["26_create_profile"] = {"size": [x1 - x0, y1 - y0], "marks": {
        "btn": [b.winfo_rootx() - x0, b.winfo_rooty() - y0, b.winfo_width(), b.winfo_height()],
        "list": [m.winfo_rootx() - x0, m.winfo_rooty() - y0, m.winfo_width(), m.winfo_height()]}}
    log("shot 26_create_profile", (x1 - x0, y1 - y0))
    m.unpost()
    m.grab_release()


@step(1200)
def s_manual():
    EX.update(mode="manual", route=False)
    app.pedal_var.set("10")
    app.mode_shown = None
    app.tick()


@step(800)
def s_manual_shot():
    dbw = app.state_badge.master.master
    shot("15_block_dbw_manual", widget=dbw, pad=2, marks={"mode": app.mode_seg, "man": app.man_frame})


def grab_toplevel(name, close):
    """Screenshot the newest dialog, then close it with `close` (answers No / Cancel)."""
    try:
        _grab(name)
    except Exception:
        import traceback
        traceback.print_exc()
    finally:
        close()


def _grab(name):
    log("grab", name)
    root.update()
    time.sleep(0.3)
    root.update()
    tops = [w for w in root.winfo_children() if w.winfo_class() in ("Toplevel", "Dialog") or
            str(w).startswith(".__tk__messagebox")]
    tops = [w for w in tops if w.winfo_ismapped()]
    if not tops:
        log("no dialog for", name)
    else:
        w = tops[-1]
        LAST[0] = str(w)
        log("dialog", LAST[0], w.winfo_class())
        full = ImageGrab.grab(xdisplay=":77")
        x, y, ww, hh = w.winfo_rootx(), w.winfo_rooty(), w.winfo_width(), w.winfo_height()
        full.crop((x - 1, y - 1, x + ww + 1, y + hh + 1)).save(os.path.join(OUT, name + ".png"))
        BOXES[name] = {"size": [ww + 2, hh + 2], "marks": {}}
        log("shot", name, (ww, hh))


def answer_no():
    """Click the message box's own No button (the box is .__tk__messagebox)."""
    top = root.nametowidget(LAST[0])
    for b in find(top, ctk.CTkButton):
        if str(b.cget("text")).strip().lower() in ("no", "cancel"):
            log("clicking", b.cget("text"))
            b.invoke()
            return
    log("no No button in", LAST[0])


@step(800)
def s_close_dialog():
    EX.update(on=True, mode="pid", engaged=True, route=True, rec=True)
    app.show_subtab("road")
    root.after(1500, grab_toplevel, "31_stop_confirm", answer_no)
    app.close_road_test()


@step(800)
def s_newrun_dialog():
    def cancel():
        for w in root.winfo_children():
            if hasattr(w, "cancel") and w.winfo_ismapped():
                w.cancel()
    app.show_subtab("controls")
    root.after(1500, grab_toplevel, "32_new_run", answer_no)
    app.new_run()
    app.show_subtab("road")


@step(1000)
def s_bev():
    EX.update(on=True, mode="pid", engaged=True, route=True, rec=True)
    app.show_subtab("road")
    app.show_right("bev")


@step(800)
def s_bev_place():
    import tkinter as tk
    host = app.bev_host
    app.bev_msg.place_forget()
    img = Image.open(os.path.join(OUT, "bev_standin.png")).convert("RGB")   # made by make_bev_standin.py
    W, H = host.winfo_width(), host.winfo_height()
    a = img.width / img.height
    w, h = (W, int(W / a)) if W / H < a else (int(H * a), H)
    app._demo_img = ImageTk.PhotoImage(img.resize((w, h)))
    tk.Label(host, image=app._demo_img, bd=0, bg="#0b1120").place(relx=0.5, rely=0.5, anchor="center")
    app.bev_state.configure(text="● running (pid 31337)", text_color="#22c55e")


@step(800)
def s_bev_shot():
    shot("18_bev_view", widget=app.mon_grid, pad=2, marks={
        "tabs": app.right_seg, "state": app.bev_state,
        "viewbev": one(app.mon["bev"][0].master, ctk.CTkButton, "View BEV")})


def fill_speed():
    """An example minute: a route (its recorded speeds), the BEV cap from 38 to 30 s ago, the car following."""
    import csv
    rows = list(csv.DictReader(open(ROUTE)))
    now = time.time()
    app.sp_speed.clear()
    app.sp_tgt.clear()
    v = None
    for k in range(601):                                  # 60 s at 10 Hz
        t = now - 60 + k * 0.1
        r = rows[min(len(rows) - 1, 350 + k)]             # route time 35-95 s
        raw = round(float(r["speed_mph"]) / 0.5) * 0.5
        ago = 60 - k * 0.1
        fin = min(raw, 10.0) if 30 <= ago <= 38 else raw
        v = fin - 0.6 if v is None else v + (fin - v) * 0.1 / 2.2   # lags the target by about 2 s
        app.sp_speed.append((t, round(v + 0.12 * ((k * 7) % 5 - 2) / 2, 2)))
        if k % 2 == 0:
            app.sp_tgt.append((t, raw, fin))


@step(1000)
def s_speed():
    app.speed_sample = lambda: None                       # keep the example data (no live sampling)
    app.sp_seg.set("60 s")
    app.sp_hist_s = 60
    fill_speed()
    app.show_right("speed")


@step(1200)
def s_speed_shot():
    fill_speed()
    app.speed_draw()
    root.update()
    shot("19_speed_view", widget=app.mon_grid, pad=2, marks={
        "tabs": app.right_seg, "hist": app.sp_seg, "plot": app.sp_host})
    app.show_right("msgs")


@step(4000)
def s_viewer():
    EX["on"] = False
    app.show_subtab("controls")
    app.show_tab("View data")


@step(3000)
def s_viewer_sel():
    v = app.viewer
    if v.run_box.get() != RUN:
        v.run_box.set(RUN)
        v.load_run(RUN)
    want = ["comma/v_ego_mps", "comma/a_ego_mps2", "comma/steer_angle_deg", "leafspy/Pack Amps",
            "leafspy/Pack Volts"]
    v.set_selected([s for s in want if s in v.signals])


@step(2500)
def s_viewer_cursor():
    v = app.viewer
    if v.t is not None:
        v.set_cursor(float(v.t[0] + 0.45 * (v.t[-1] - v.t[0])))


@step(1500)
def s_viewer_shot():
    v = app.viewer
    open_btn = one(v.file_box.master, ctk.CTkButton, "Open folder")
    shot("20_viewer_plots", marks={"run": v.run_box, "file": v.file_box, "open": open_btn, "layout": v.layout,
                                   "xmode": v.xmode, "sig": v.sig_btn, "chips": v.chips, "view": v.view,
                                   "map": v.map_canvas.get_tk_widget(), "grid": v.grid_r.master,
                                   "plot": v.canvas.get_tk_widget()})
    shot("21_viewer_toolbar", widget=v.grid_r.master, pad=4, marks={
        "grid": v.grid_r, "from": v.win_from, "to": v.win_to})
    shot("22_viewer_map", widget=v.map_canvas.get_tk_widget().master, pad=4)


@step(1500)
def s_picker():
    app.viewer.open_picker()


@step(1200)
def s_picker_shot():
    v = app.viewer
    p = v.picker
    ent = one(p, ctk.CTkEntry)
    ent.insert(0, "pack")
    p.q.set("pack")
    root.update()
    time.sleep(0.3)
    root.update()
    full = ImageGrab.grab(xdisplay=":77")
    x, y, w, h = p.winfo_rootx(), p.winfo_rooty(), p.winfo_width(), p.winfo_height()
    full.crop((x, y, x + w, y + h)).save(os.path.join(OUT, "23_signal_picker.png"))
    BOXES["23_signal_picker"] = {"size": [w, h], "marks": {}}
    log("shot 23_signal_picker", (w, h))
    p.destroy()


@step(800)
def s_onepanel():
    app.viewer.layout.set("One panel")
    app.viewer.plot()


@step(1500)
def s_onepanel_shot():
    shot("24_viewer_one_panel")
    app.viewer.layout.set("Separate panels")
    app.viewer.plot()


@step(800)
def s_images():
    v = app.viewer
    v.view.set("Image view")
    v.set_view("Image view")


@step(4000)
def s_images_shot():
    v = app.viewer
    marks = {"view": v.view}
    try:
        marks.update(play=v.play_btn, speed=v.speed)
    except AttributeError:
        pass
    shot("25_viewer_images", marks=marks)


def run(i=0):
    if i >= len(STEPS):
        with open(os.path.join(OUT, "boxes.json"), "w") as f:
            json.dump(BOXES, f, indent=1)
        log("done", len(BOXES), "shots")
        root.destroy()
        return
    f, ms = STEPS[i]
    log("step", f.__name__)
    try:
        f()
    except Exception:
        import traceback
        traceback.print_exc()
    root.after(ms, run, i + 1)


root.after(1500, run)
root.mainloop()
