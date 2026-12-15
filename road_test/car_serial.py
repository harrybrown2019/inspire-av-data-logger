#!/usr/bin/env python3
"""Host-side serial controller for the PS5_Serial.ino drive-by-wire firmware.

Sends steering / accelerator / brake / engage frames to the ESP32 at a fixed
rate. The firmware disengages if it sees no valid frame for 250 ms, so the
sender thread must keep running for as long as you want DBW engaged.

Frame format (one ASCII line):  $C,<steerDeg>,<accel>,<brake>,<engage>*HH\n
    steerDeg  -90 .. +90 (deg target; + = same sign as the CAN 0x002 angle)
    accel     0.0 .. 1.0
    brake     0.0 .. 1.0
    engage    1 = DBW requested, 0 = off   (level, not a toggle)
    HH        XOR of every char between '$' and '*', 2 hex digits

Use as a library:
    from car_serial import CarLink
    with CarLink() as car:          # auto-detects the ESP32 port
        car.engage()
        car.set(steer_deg=10, accel=0.1, brake=0.0)
        ...
    # leaving the block sends engage=0 + full rest before closing

Or run it for interactive keyboard control:
    python3 car_serial.py            # or --port /dev/ttyUSBn

Or as a ROS 2 node (topics under /dbw, see ros_bridge() below):
    python3 car_serial.py --ros [--ros-args -p cmd_timeout:=0.5]
"""

import argparse
import math
import threading
import time

import serial
import serial.tools.list_ports

STEER_MAX_DEG = 90.0

# USB-serial bridges used on ESP32 dev boards: CP210x, CH340/CH9102, FTDI, Espressif native USB
ESP_USB_VIDS = {0x10C4, 0x1A86, 0x0403, 0x303A}


def find_esp32_port():
    """Return the single ESP32-looking serial port, or raise if none / several."""
    hits = [p.device for p in serial.tools.list_ports.comports() if p.vid in ESP_USB_VIDS]
    if len(hits) != 1:
        raise SystemExit(f"Expected one ESP32 serial port, found {hits or 'none'} -- pass --port explicitly")
    return hits[0]


def _checksum(body: str) -> str:
    c = 0
    for ch in body:
        c ^= ord(ch)
    return f"{c:02X}"


def make_frame(body: str) -> bytes:
    return f"${body}*{_checksum(body)}\n".encode("ascii")


_TELEM_STATES = {"S": "SAFE", "D": "DBW", "T": "TRIP"}


def parse_telem(line):
    """Parse '$T,<S|D|T>,ang,tgt,relays,accel,brake,canAgeMs[,adsBrakeV]*HH' -> dict, or None if bad.

    adsBrakeV (brake-pedal sensor voltage, firmware from 2026-12-03) is optional so old firmware
    still parses; "ads_brake_v" is None when absent or when the firmware has no ADS (sends -1).
    """
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, hh = line[1:].partition("*")
    if _checksum(body) != hh.strip().upper():
        return None
    f = body.split(",")
    if len(f) not in (8, 9) or f[0] != "T" or f[1] not in _TELEM_STATES:
        return None
    try:
        t = {"state": _TELEM_STATES[f[1]], "angle_deg": float(f[2]), "target_deg": float(f[3]),
             "relays": f[4] == "1", "accel": float(f[5]), "brake": float(f[6]),
             "can_age_ms": int(f[7]), "ads_brake_v": None}
        if len(f) == 9:
            v = float(f[8])
            t["ads_brake_v"] = v if v >= 0 else None
        return t
    except ValueError:
        return None


def _clamp(v, lo, hi):
    return max(lo, min(hi, float(v)))


class BrakePedalEstimator:
    """Driver brake-pedal position 0..1 from the ADS brake-sensor voltage (/dbw/ads_brake_v).

    ADS AIN0 = brake sensor channel 1 (relay 8), the same signal the firmware emulates as
    BRAKE1_0 3.38 V (0 %) -> BRAKE1_100 1.48 V (100 %): it FALLS as the pedal is pressed.
        pos = clip((rest - V) / (rest - full_v), 0, 1)
    rest = rest_v (3.43 V, measured disengaged median over all bags to 2026-11-03) while
    disengaged. While the DBW relays are ON the reading sits 0.06-0.15 V lower with the foot
    off, so rest = mean of the samples between base_skip_s and base_end_s (0.2-0.7 s) after
    engage -- time-based so it works at any rate (20 Hz $T telemetry or 2-5 Hz text lines) and
    skips the relay-switch transient, like the firmware's 500 ms grace. Engage is done foot-off,
    the same assumption as the firmware's override baseline; nothing is returned until then.
    Readings below min_valid_v (ADS glitches read exactly 0.0) are ignored (None).
    This is the DRIVER's pedal only -- DBW's own braking barely moves this signal.
    full_v = 1.77 V: measured 2026-12-03 with brake_full_cal.py (READY, Park, 3 full presses
    1.766/1.765/1.769 V, rest 3.426 V). The firmware's BRAKE1_100 = 1.48 V is below what the
    real pedal reaches, so positions use 1.77 (span 1.66 V).
    Time t is seconds on any monotonic clock (default time.monotonic(); bags pass receive time).
    Shared by car_serial.py --ros (/dbw/brake_meas) and brake_pedal_from_bag.py.
    """

    def __init__(self, rest_v=3.43, full_v=1.77, base_skip_s=0.2, base_end_s=0.7, min_valid_v=1.0):
        self.rest_v, self.full_v, self.min_valid_v = rest_v, full_v, min_valid_v
        self.base_skip_s, self.base_end_s = base_skip_s, base_end_s
        self.engaged = False
        self.baseline = None
        self._base = []
        self._t_engage = 0.0

    def set_engaged(self, engaged, t=None):
        engaged = bool(engaged)
        if engaged != self.engaged:
            self.engaged = engaged
            self.baseline = None
            self._base = []
            self._t_engage = time.monotonic() if t is None else t

    def sample(self, v, t=None):
        """Feed one ADS brake voltage; returns position 0..1, or None (glitch / baseline pending)."""
        if v is None or not math.isfinite(v) or v < self.min_valid_v:
            return None
        if self.engaged:
            if self.baseline is None:
                dt = (time.monotonic() if t is None else t) - self._t_engage
                if dt < self.base_skip_s:
                    return None                      # relays just switched: reading still settling
                if dt <= self.base_end_s or not self._base:
                    self._base.append(v)             # (a late first sample still starts the baseline)
                    if dt <= self.base_end_s:
                        return None
                self.baseline = sum(self._base) / len(self._base)
            rest = self.baseline
        else:
            rest = self.rest_v
        span = rest - self.full_v
        if span <= 0.1:
            return None
        return _clamp((rest - v) / span, 0.0, 1.0)


class CarLink:
    def __init__(self, port=None, baud=115200, rate_hz=50.0, on_line=None, on_telem=None):
        self.rate_hz = rate_hz
        self.on_line = on_line or (lambda line: None)
        self.on_telem = on_telem or (lambda telem: None)
        self.telem = None              # latest parsed $T telemetry frame (dict), ~20 Hz
        self._lock = threading.Lock()
        self._steer = 0.0
        self._accel = 0.0
        self._brake = 0.0
        self._engage = False
        self._running = False
        self.lost = threading.Event()  # set when the USB serial device vanishes (re-enumerated, unplugged)
        self.last_status = ""          # most recent "[SAFE]/[DBW ]/[TRIP]" status line from the ESP

        # Keep DTR/RTS low so opening the port doesn't reset the ESP32
        # (on most dev boards those lines drive EN / GPIO0).
        port = port or find_esp32_port()
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.1
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()

        self._running = True
        self._tx = threading.Thread(target=self._tx_loop, daemon=True)
        self._rx = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx.start()
        # Opening a CP2102 on Linux can still pulse DTR/RTS, which resets the
        # ESP32 and occasionally leaves it in the ROM download mode (silent,
        # ignores frames). Don't send anything until firmware status shows up.
        if not self._wait_ready(4.0):
            self.on_line("[host] no status from ESP32 -- resetting it (EN pulse, GPIO0 high)")
            self.ser.dtr = False          # GPIO0 high -> normal boot
            self.ser.rts = True           # EN low
            time.sleep(0.1)
            self.ser.rts = False
            if not self._wait_ready(6.0):
                self._running = False
                self.ser.close()
                raise RuntimeError(f"ESP32 on {port} is not reporting status -- not sending commands")
        self._tx.start()

    def _wait_ready(self, timeout):
        """True once a fresh [SAFE]/[DBW ]/[TRIP] status line arrives."""
        self.last_status = ""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if self.last_status:
                return True
            time.sleep(0.05)
        return False

    # ---- commands ----
    def set(self, steer_deg=None, accel=None, brake=None):
        with self._lock:
            if steer_deg is not None:
                self._steer = _clamp(steer_deg, -STEER_MAX_DEG, STEER_MAX_DEG)
            if accel is not None:
                self._accel = _clamp(accel, 0.0, 1.0)
            if brake is not None:
                self._brake = _clamp(brake, 0.0, 1.0)

    def engage(self):
        with self._lock:
            self._engage = True

    def disengage(self):
        """Drop DBW: zero pedals, centre target, engage=0."""
        with self._lock:
            self._engage = False
            self._accel = 0.0
            self._brake = 0.0
            self._steer = 0.0

    def rearm(self):
        """After a firmware trip/override: send engage=0 briefly, then engage=1."""
        with self._lock:
            self._engage = False
        time.sleep(3.0 / self.rate_hz)
        self.engage()

    def set_resp_scale(self, scale):
        self._write(make_frame(f"R,{_clamp(scale, 0.3, 3.0):.2f}"))

    def send_raw_line(self, text):
        """For 'd' (dump cal log) / 'x' (erase cal log), only honoured while disengaged."""
        self._write((text.strip() + "\n").encode("ascii"))

    def state(self):
        with self._lock:
            return self._steer, self._accel, self._brake, self._engage

    # ---- plumbing ----
    def _write(self, data: bytes):
        if self.lost.is_set():
            return
        try:
            self.ser.write(data)
        except (serial.SerialException, OSError) as e:
            # EIO etc.: the CP2102 dropped off USB (e.g. car start power dip) and came back
            # under a new /dev/ttyUSBn -- this handle is dead for good. Report once.
            self.lost.set()
            self.on_line(f"[host] serial write failed: {e} -- ESP32 USB link lost")

    def _tx_loop(self):
        period = 1.0 / self.rate_hz
        nxt = time.monotonic()
        while self._running:
            s, a, b, e = self.state()
            self._write(make_frame(f"C,{s:.2f},{a:.3f},{b:.3f},{int(e)}"))
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()

    def _rx_loop(self):
        while self._running:
            try:
                raw = self.ser.readline()
            except (serial.SerialException, OSError, TypeError) as e:
                if self._running:            # errors after close() are expected
                    self.lost.set()
                    self.on_line(f"[host] serial read failed: {e} -- ESP32 USB link lost")
                return
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").rstrip()
            if line.startswith("$T,"):
                t = parse_telem(line)
                if t:
                    self.telem = t
                    self.on_telem(t)
                continue                        # machine-only, not passed to on_line
            if line.startswith(("[SAFE]", "[DBW ]", "[TRIP]")):
                self.last_status = line
            self.on_line(line)

    def close(self):
        if not self._running:
            return
        self.disengage()
        time.sleep(0.2)                 # let a few engage=0 frames go out
        self._running = False
        self._tx.join(timeout=1)
        try:
            self.ser.close()
        except (serial.SerialException, OSError):
            pass                        # device already gone

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


# ============================ interactive keyboard UI ============================
HELP = """\
 Left/Right : steer -/+ STEP deg        c : centre steering
 Up         : accel +STEP (brake -> 0)  Down : brake +STEP (accel -> 0)
 Space      : accel 0, brake 0          b    : FULL BRAKE
 e          : engage / re-arm           o    : disengage (DBW off)
 + / -      : respScale up / down       q    : quit (disengages)
"""


def interactive(port, baud, steer_step, pedal_step):
    import collections
    import curses

    log = collections.deque(maxlen=200)
    log_lock = threading.Lock()

    def on_line(line):
        with log_lock:
            log.append(line)

    def ui(stdscr):
        curses.curs_set(0)
        stdscr.nodelay(True)
        stdscr.timeout(50)
        resp = 1.0
        with CarLink(port, baud, on_line=on_line) as car:
            while True:
                k = stdscr.getch()
                s, a, b, e = car.state()
                if k in (ord("q"), ord("Q")):
                    break
                elif k == curses.KEY_LEFT:
                    car.set(steer_deg=s - steer_step)
                elif k == curses.KEY_RIGHT:
                    car.set(steer_deg=s + steer_step)
                elif k == ord("c"):
                    car.set(steer_deg=0)
                elif k == curses.KEY_UP:
                    car.set(accel=a + pedal_step, brake=0)
                elif k == curses.KEY_DOWN:
                    car.set(brake=b + pedal_step, accel=0)
                elif k == ord(" "):
                    car.set(accel=0, brake=0)
                elif k == ord("b"):
                    car.set(accel=0, brake=1.0)
                elif k == ord("e"):
                    car.rearm()
                elif k == ord("o"):
                    car.disengage()
                elif k in (ord("+"), ord("=")):
                    resp = min(resp * 1.1, 3.0)
                    car.set_resp_scale(resp)
                elif k == ord("-"):
                    resp = max(resp / 1.1, 0.3)
                    car.set_resp_scale(resp)

                s, a, b, e = car.state()
                h, w = stdscr.getmaxyx()
                stdscr.erase()
                stdscr.addnstr(0, 0, f"PS5_Serial host  port {port}   (q to quit)", w - 1, curses.A_BOLD)
                stdscr.addnstr(1, 0, f" CMD  engage {'ON ' if e else 'off'}  steer {s:+6.1f} deg  "
                                     f"accel {a:4.2f}  brake {b:4.2f}  resp {resp:.2f}", w - 1,
                               curses.A_REVERSE if e else 0)
                stdscr.addnstr(2, 0, " ESP  " + (car.last_status or "(no status yet)"), w - 1)
                for i, ln in enumerate(HELP.splitlines()):
                    if 4 + i < h:
                        stdscr.addnstr(4 + i, 0, ln, w - 1)
                top = 4 + len(HELP.splitlines()) + 1
                with log_lock:
                    tail = list(log)[-(max(h - top, 0)):]
                for i, ln in enumerate(tail):
                    stdscr.addnstr(top + i, 0, ln, w - 1)
                stdscr.refresh()

    curses.wrapper(ui)


# ============================ ROS 2 bridge ============================
# Topics (std_msgs only, so nothing to build):
#   subscribed  /dbw/engage        Bool     True = engage, False = disengage
#               /dbw/steering_cmd  Float32  target angle, deg, -90..+90
#               /dbw/accel_cmd         Float32  0..1
#               /dbw/brake_cmd         Float32  0..1
#               /dbw/heartbeat     Bool     True = operator alive (dbw_console.py, 20 Hz); only
#                                           refreshes cmd_timeout, changes no command
#   published   /dbw/engaged       Bool     relays actually ON          (20 Hz, ESP32 $T telemetry)
#               /dbw/state         String   SAFE / DBW / TRIP           (20 Hz)
#               /dbw/steering_meas Float32  measured CAN angle     (20 Hz)
#               /dbw/status        String   raw ESP32 status line       (2 Hz, for humans)
#               /dbw/ads_brake_v   Float32  ADS brake-sensor pin, V     (20 Hz from the $T telemetry with
#                                           firmware >= 2026-12-03; older firmware: 2 Hz / 5 Hz engaged)
#               /dbw/ads_steer_v   Float32  ADS steer-sensor pin, V     (2 Hz; 5 Hz while engaged)
#               /dbw/brake_meas Float32 DRIVER brake pedal 0..1 from ads_brake_v, computed HERE (same rate;
#                                           see BrakePedalEstimator; params brake_rest_v, brake_full_v)
# Safety:
#   - commands must keep arriving: if none of steering/accel/brake/heartbeat is received
#     for cmd_timeout s while engaged, the bridge disengages (publish
#     /dbw/engage True again to resume). The ESP32's own 250 ms serial
#     watchdog still covers the bridge itself dying.
#     cmd_timeout:=0 turns this off ("latched" mode, for hand testing with
#     `ros2 topic pub --once`): each command then holds until changed.
#   - steering/accel/brake commands are IGNORED while disengaged (not latched for the next
#     engage); after engaging, the next published value takes effect.
#   - a firmware trip / driver override drops the engage request; it never
#     re-engages by itself -- publish /dbw/engage True again.
#   - Ctrl-C / node shutdown disengages before closing the port.
import math
import re

_STATUS_RE = re.compile(r"^\[(SAFE|DBW |TRIP)\].*?\bang (-?[\d.]+).*relays (ON|off)")
# "[ADS] brake(AIN0) 3.412  steer(AIN3) 2.461 ..."  (2 Hz)  and, while engaged (ADS_DEBUG),
# "[ads-dbg] ... brake AIN0 3.412 base ... steer AIN3 2.461 base ..."  (5 Hz)
_ADS_RE = re.compile(r"^\[ADS\] brake\(AIN\d\) (-?[\d.]+)\s+steer\(AIN\d\) (-?[\d.]+)")
_ADS_DBG_RE = re.compile(r"^\[ads-dbg\].*?brake AIN\d (-?[\d.]+) base.*?steer AIN\d (-?[\d.]+) base")


def ros_bridge(port, baud, ros_args):
    import rclpy
    import rclpy.executors
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32, String

    class DbwBridge(Node):
        def __init__(self):
            super().__init__("dbw_serial_bridge")
            from rcl_interfaces.msg import ParameterDescriptor
            self.cmd_timeout = float(self.declare_parameter(       # accepts 0 as well as 0.0
                "cmd_timeout", 0.5, ParameterDescriptor(dynamic_typing=True)).value)
            self.engage_req = False
            self.last_cmd = 0.0
            self.pub_engaged = self.create_publisher(Bool, "dbw/engaged", 10)
            self.pub_state = self.create_publisher(String, "dbw/state", 10)
            self.pub_angle = self.create_publisher(Float32, "dbw/steering_meas", 10)
            self.pub_status = self.create_publisher(String, "dbw/status", 10)
            self.pub_ads_brake = self.create_publisher(Float32, "dbw/ads_brake_v", 10)
            self.pub_ads_steer = self.create_publisher(Float32, "dbw/ads_steer_v", 10)
            self.pub_pedal = self.create_publisher(Float32, "dbw/brake_meas", 10)
            self.telem_brake = False                  # True once $T frames carry the brake voltage
            self.pedal = BrakePedalEstimator(
                rest_v=float(self.declare_parameter("brake_rest_v", 3.43, ParameterDescriptor(dynamic_typing=True)).value),
                full_v=float(self.declare_parameter("brake_full_v", 1.77, ParameterDescriptor(dynamic_typing=True)).value))
            self.car = CarLink(port, baud, on_line=self.on_line, on_telem=self.on_telem)
            self.create_subscription(Bool, "dbw/engage", self.on_engage, 10)
            self.create_subscription(Float32, "dbw/steering_cmd", lambda m: self.on_cmd(steer_deg=m.data), 10)
            self.create_subscription(Float32, "dbw/accel_cmd", lambda m: self.on_cmd(accel=m.data), 10)
            self.create_subscription(Float32, "dbw/brake_cmd", lambda m: self.on_cmd(brake=m.data), 10)
            self.create_subscription(Bool, "dbw/heartbeat", self.on_heartbeat, 10)
            self.create_timer(0.05, self.watchdog)
            self.create_timer(0.2, self.check_link)
            self.get_logger().info(f"DBW bridge up on {self.car.ser.port}, cmd_timeout {self.cmd_timeout} s")
            if self.cmd_timeout <= 0:
                self.get_logger().warn("cmd_timeout <= 0: LATCHED mode -- each command holds its last value "
                                       "until changed; a crashed/hung publisher will NOT disengage the car")

        def on_cmd(self, **kw):
            (val,) = kw.values()
            if not math.isfinite(val):
                self.get_logger().warn(f"ignoring non-finite command {kw}")
                return
            if not self.engage_req:
                # Disengaged: don't store it. Otherwise a value published while SAFE (e.g. a staircase
                # run before 'e', 23:00 bag) is latched and applied the instant DBW engages.
                return
            self.car.set(**kw)
            self.last_cmd = time.monotonic()

        def on_heartbeat(self, msg):                  # operator console alive: keep engage, change nothing
            if msg.data:
                self.last_cmd = time.monotonic()

        def on_engage(self, msg):
            if msg.data and not self.engage_req:
                self.engage_req = True
                self.last_cmd = time.monotonic()      # grace period to start sending commands
                self.car.engage()
                self.get_logger().info("engage requested")
            elif not msg.data and self.engage_req:
                self.drop("disengage requested")

        def drop(self, why):
            self.engage_req = False
            self.car.disengage()                      # engage=0 + zero commands (also clears a firmware trip)
            self.get_logger().warn(f"{why} -> disengaged")

        def watchdog(self):
            if self.cmd_timeout <= 0:                 # latched mode: commands hold until changed
                return
            if self.engage_req and time.monotonic() - self.last_cmd > self.cmd_timeout:
                self.drop(f"no steering/accel/brake/heartbeat for {self.cmd_timeout} s")

        def check_link(self):
            # Dead USB handle: exit non-zero so road_test.sh's retry loop re-detects the port.
            # engage_req is never restored, so the new instance comes up disengaged.
            if self.car.lost.is_set():
                self.get_logger().error("ESP32 USB device lost -- exiting so the port is re-detected")
                raise SystemExit(1)

        def publish_brake_v(self, v):
            self.pub_ads_brake.publish(Float32(data=v))
            pos = self.pedal.sample(v)                # voltage -> pedal 0..1 on the PC, not the ESP32
            if pos is not None:
                self.pub_pedal.publish(Float32(data=pos))

        def on_telem(self, t):                        # RX thread, ~20 Hz
            if not rclpy.ok():                        # shutting down (Ctrl-C) -- context is gone
                return
            self.pub_state.publish(String(data=t["state"]))
            self.pub_engaged.publish(Bool(data=t["relays"]))
            self.pedal.set_engaged(t["relays"])
            self.pub_angle.publish(Float32(data=t["angle_deg"]))
            if t["ads_brake_v"] is not None:          # 20 Hz brake voltage (new firmware)
                self.telem_brake = True
                self.publish_brake_v(t["ads_brake_v"])
            if t["state"] == "TRIP" and self.engage_req:
                self.drop("ESP32 tripped")

        def on_line(self, line):                      # RX thread
            if not rclpy.ok():
                return
            if _STATUS_RE.match(line):
                self.pub_status.publish(String(data=line))
            elif (m := _ADS_RE.match(line) or _ADS_DBG_RE.match(line)):
                self.pub_ads_steer.publish(Float32(data=float(m.group(2))))      # torque stays 2 Hz
                if not self.telem_brake:              # old firmware: brake V only in this text line
                    self.publish_brake_v(float(m.group(1)))
            elif "OVERRIDE" in line or "!! TRIP" in line or "link LOST" in line or "failed" in line:
                self.get_logger().warn(line.strip())
            elif "[host]" in line:
                self.get_logger().info(line.strip())

    rclpy.init(args=ros_args)
    node = DbwBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.car.close()                              # disengages first
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="default: auto-detect the ESP32 (never the Xsens IMU)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--steer-step", type=float, default=5.0, help="deg per Left/Right press")
    ap.add_argument("--pedal-step", type=float, default=0.05, help="per Up/Down press (0..1)")
    ap.add_argument("--dump-cal", action="store_true", help="dump /cal.csv from the ESP and exit")
    ap.add_argument("--ros", action="store_true", help="run as a ROS 2 node (topics under /dbw)")
    args, ros_args = ap.parse_known_args()

    if args.ros:
        ros_bridge(args.port, args.baud, ros_args)
        return
    if ros_args:
        ap.error(f"unrecognized arguments: {' '.join(ros_args)}")

    if args.dump_cal:
        done = threading.Event()

        def on_line(line):
            print(line)
            if "END CAL LOG DUMP" in line:
                done.set()

        with CarLink(args.port, args.baud, on_line=on_line) as car:
            time.sleep(0.5)
            car.send_raw_line("d")
            done.wait(timeout=300)      # a full 256 KB log takes ~2 min at 115200
        return

    args.port = args.port or find_esp32_port()
    interactive(args.port, args.baud, args.steer_step, args.pedal_step)


if __name__ == "__main__":
    main()
