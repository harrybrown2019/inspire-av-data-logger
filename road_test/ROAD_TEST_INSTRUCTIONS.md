# Road Test Instructions: DBW + Route Speed + BEV

How to run a road test of the Nissan Leaf drive-by-wire speed control:

- the DBW tmux session (`road_test.sh`)
- the three-camera bird's-eye view (BEV) with the steering-based path box (`run_bev.sh`)
- a ROS bag recording (`record_bag.sh`)

Last updated: 2026-12-15. The road test is now driven from the data logger GUI
(**Collect data › Road test**); no command-line input is needed. The terminal
commands below still work for debugging.

---

## 0. Before you start

- **e-Pedal OFF.** This is the setup that worked in testing.
- **No Chrome tab using the camera.** A browser tab holding a camera stops the BEV from opening it.
- **Ignition OFF** while plugging in or unplugging the ESP32 USB, and when flashing firmware.

---

## 1. DBW session

In the GUI: **Collect data › Road test › ▶ Start road test**. This runs
`./road_test.sh start`, which starts the tmux session in the background (no
terminal). From a terminal, `./road_test.sh` does the same and attaches to it;
**Terminal view (debug)** in the GUI does that too.

What starts automatically (background tmux panes; the GUI's monitor shows each
one's status and last line):

| Pane | What runs |
|---|---|
| xsens | Xsens MTi driver (GPS position and velocity) |
| ouster | Ouster lidar driver, started once the sensor answers on the network |
| bev cameras | `~/data_acquisition/code/CamBEV/run_bev.sh`: 3 cameras, fused BEV window (shown inside the GUI: Road test > BEV view tab, next to Messages), `/bev/path_obstacle`, camera topics for the bag. `BEV_OPTS=--display-bev` (or the GUI's "BEV window only" switch) = fused BEV only; `NO_BEV=1` = don't start it |
| car_serial | `car_serial.py --ros`, started automatically |
| speed_pid | speed PID, target 0 mph |
| ESP32 status | `/dbw/status` monitor |
| route_speed (right, top) | idle until the GUI's **▶ Start route** runs `route_speed.py` here |
| gui bridge (right, bottom) | `dbw_gui_bridge.py`: the GUI's console (heartbeat, engage/disengage, speed_pid settings, monitor); no input |

- **Ignition off:** the car_serial pane shows
  `car_serial exited -- ignition ON? retry in 5 s`.
  Turn the ignition ON and it connects by itself within 5 s.
- **route_speed defaults:** 100% of the recorded speeds (`--scale 1.0`), a 4 s lookahead (`--lookahead-s 4`), and a 20 mph cap (`--max-mph`).
- **Route file:** the newest `route_*.csv` in this folder, currently `route_2026_11_03-13_40_36.csv`.
- **Other route or options:**
  ```bash
  ROUTE_CSV=route_x.csv ./road_test.sh
  ROUTE_OPTS="--scale 0.8 --lookahead-s 4" ./road_test.sh
  ```

---

## 2. BEV (part of the DBW session)

The BEV starts with the road test, in the **bev cameras** pane. Until
car_serial connects, the path box is drawn straight ahead; it follows the
steering angle from then on. **■ Stop BEV** / **▶ Start BEV** in the GUI stop
it and run it in the same pane again. By hand, for testing without the session:

```bash
cd ~/data_acquisition/code/CamBEV
./run_bev.sh                 # camera views + fused BEV
./run_bev.sh --display-bev   # fused BEV only
./run_bev.sh --no-trajectory # no purple path box / no ROS link
```

Check:

- The log shows `Steering trajectory: listening on /dbw/status + /dbw/steering_meas`.
- **The purple box:**
  - starts at the front bumper
  - is 35 m long and 7 m wide (±3.5 m from the centre line)
  - bends with the steering wheel; + = right turn, steering ratio 17:1
- **Gray `steer +0 (assumed…)` text** in the corner means no steering angle is arriving. The box is then drawn straight ahead (0°).
- **A person, car, truck, bus, motorcycle or stop sign inside the box** (no other sign or object counts):
  - the box turns **red**
  - `/bev/path_obstacle` is published as `True`
  - route_speed caps its target at **10 mph**
- Press `q` or `Esc` in the BEV window to stop.

BEV settings are in `~/data_acquisition/code/CamBEV/configs/three_camera_bev_local.yaml`, in the `trajectory:` block:

- `length_m`, `width_m`: box size
- `obstacle_classes`: which detections count
- `rear_axle_behind_origin_m`: an estimate; measure it on the car

---

## 3. Terminal 3: record the ROS bag

```bash
cd ~/Downloads/PS5_Serial
./record_bag.sh /bev/path_obstacle
```

- Adding `/bev/path_obstacle` records the BEV obstacle signal, so the 10 mph cap can be checked afterwards.
- Before driving, check the output lists `Subscribed to topic` for `/dbw/accel_cmd`, `/filter/velocity` and `/gnss`.
- The bag is saved as `rosbag2_<date-time>` in `~/Downloads/PS5_Serial`.

---

## 4. Drive

All of this is in the GUI's **Road test** tab (the console commands are the
same, for a terminal: `python3 dbw_console.py`).

1. **Target first:** PID speed control, type `5` mph, **Set target** (a quick
   check), or pick a route CSV.
2. **▶ ENGAGE** (engages at once, no dialog): foot off the brake first, hands still for about 1 s.
   The badge turns **DBW**.
3. **Follow the route:** **▶ Start route** (PID speed control). The
   route_speed line in the monitor and the Messages show one of:
   - `BEV: path clear`
   - `BEV: object in path -> target capped at 10 mph`
   - `BEV: nothing on /bev/path_obstacle yet -- no obstacle cap`: the BEV is not running
   - `BEV: ... silent > 1 s -> capping at 10 mph (fail-safe)`: the BEV stopped
4. **■ Stop route** sets the target to 0 and goes back to the typed target.
5. **Settings** (accel / brake cap, accel rise, step, hold, kp, ki): edit,
   then **Apply settings**; only the changed values are sent.

Console commands:

| Command | Meaning |
|---|---|
| `e` / `d` | engage / disengage |
| `mode pid` / `mode manual` | speed PID (default) / constant pedal positions |
| `s 15` | PID mode: target 15 mph |
| `ap 10` / `bp 15` / `p0` | manual mode: accelerator 10 % / brake 15 % / both 0 |
| `amax 20` / `bmax 30` | PID throttle / brake cap, % |
| `arate 0.06` | throttle rise limit, pedal/s |
| `astep 0.03` / `ahold 1.0` | throttle step size / hold time |
| `kp 0.02` / `ki 0.02` | PID gains |
| `h` | help |

### Control modes

`speed_pid` has two modes. The data logger GUI's **Road test** tab has the same
controls; they type these commands into the console pane, so they show there too.

- **PID speed control** (`mode pid`, the default): the PID drives to a target
  speed. Type it with `s 15`, or let `route_speed.py` (route_speed pane) set it from a
  route CSV. In the GUI: **Set target**, or pick a CSV and **▶ Start route** /
  **■ Stop route**.
- **Manual pedal positions** (`mode manual`): a constant position for ONE
  pedal. `ap 10` holds the accelerator at 10 % (brake 0); `bp 15` holds the
  brake at 15 % (accelerator 0); `p0` releases both.
  - Still capped by `amax` (20 %) and `bmax` (30 %); raise the cap to go higher.
  - The accelerator rises in 3 % steps, at most one change per second, like
    the PID (the Leaf cuts a jumping throttle); it settles on the exact value.
    The brake applies at once.
  - Route targets are ignored in manual mode.

Safety rules:

- Changing the mode sets the target to 0 and both manual pedals to 0. If you
  are engaged, the car slows down (the PID brakes, manual coasts).
- Disengaging (`d`, F12, brake pedal, GPS loss) sets the manual pedals to 0,
  so `e` never resumes an old pedal by itself. The PID target is kept, as
  before.
- A session started before this change runs the old `speed_pid`: stop the
  road test and start it again to get the modes.

---

## Disengage (any time)

- **⏻ DISENGAGE** in the GUI (on the Road test tab)
- **F12** in the GUI or in any tmux pane
- **Press the brake pedal**

After an override or trip, **▶ ENGAGE** again.

---

## Shutdown

1. Disengage.
2. GUI: stop the recording, **■ Stop BEV**, then **■ Stop road test** (closes
   the whole session; it asks first).
3. **Ignition OFF** before unplugging the ESP32 USB.

---

## After the test

Useful scripts in `~/Downloads/PS5_Serial`:

```bash
# make a new route from a manual drive
python3 -P export_route_csv.py <bag> route_new.csv

# speed/target + pedal plots (dump the bag to text first)
python3 -P dump.py <bag> > run.txt
python3 -P plot_run.py run.txt run.png "my run title"

# lat / lon / speed 3D plot
python3 -P plot3d.py <bag> route3d.png
```
