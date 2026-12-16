# Rosbag topics (`record_bag.sh`)

Every topic recorded by `record_bag.sh`. Rates were measured from `rosbag2_2026_11_03-23_45_50`
(189 s) unless a topic was not in that bag; units and frames come from the code and from sample
messages in that bag.

## Topic names (renamed 2026-12-03)

Command topics end in `_cmd`, measurement topics in `_meas`. Bags recorded before 2026-12-03 use
the old names (`plot_run.py` accepts both).

| New name | Old name (older bags) | Meaning |
|---|---|---|
| `/dbw/steering_cmd` | `/dbw/steering_deg` | Steering-wheel angle command, degrees |
| `/dbw/accel_cmd` | `/dbw/accel` | Throttle command, 0–1 |
| `/dbw/brake_cmd` | `/dbw/brake` | Brake command, 0–1 |
| `/dbw/steering_meas` | `/dbw/steering_angle_deg` (not recorded before 2026-12-03) | Measured steering-wheel angle from CAN, degrees |
| `/dbw/brake_meas` | `/dbw/brake_pedal_pos` (never in a bag) | Measured **driver** brake pedal, 0–1 |
| `/speed_pid/speed_meas` | `/speed_pid/v_mph` | Measured ground speed, mph |

## Commanded vs. applied vs. measured

| Signal | Commanded (PC → ESP32) | Applied (ESP32 output to the car) | Measured (from the car) |
|---|---|---|---|
| Steering | `/dbw/steering_cmd`, degrees (empty in speed-PID runs: nothing steers) | `tgt` field in `/dbw/status` | `/dbw/steering_meas`, 20 Hz, CAN 0x002 (recorded from 2026-12-03); also `ang` in `/dbw/status`, 2 Hz |
| Throttle | `/dbw/accel_cmd`, 0–1 | `acc` in `/dbw/status` | None (no throttle-pedal sensor is read) |
| Brake | `/dbw/brake_cmd`, 0–1 | `brk` in `/dbw/status` | Driver's pedal only: `/dbw/brake_meas`, 0–1 (recorded from 2026-12-03; older bags: `brake_pedal_from_bag.py`), from the sensor voltage `/dbw/ads_brake_v` |
| Speed | `v_target` / route target (see `/rosout`) | — | `/speed_pid/speed_meas` (from `/filter/velocity`) |

The BEV's predicted-path box uses the measured steering angle: it subscribes to
`/dbw/steering_meas` and `/dbw/status` (`ang` field) and uses the freshest; with neither
for 1 s it assumes 0° (straight, labelled "assumed").

## DBW: ESP32 and the speed controller

| Topic | Type | Published by | Rate | What it is / units |
|---|---|---|---|---|
| `/dbw/accel_cmd` | Float32 | `speed_pid.py` | 20 Hz | **Commanded** throttle pedal, 0–1 (0.20 = 20%). Capped by `amax`, rate-limited and stepped (`arate`, `astep`, `ahold`). |
| `/dbw/brake_cmd` | Float32 | `speed_pid.py` | 20 Hz | **Commanded** brake, 0–1. Capped by `bmax`, default 30%. |
| `/dbw/steering_cmd` | Float32 | Whatever is steering, if anything | Not in the 11-03 bag | Commanded steering-wheel angle, degrees, −90 to +90 (+ = right turn). Missing because nothing published steering commands in that run. |
| `/dbw/steering_meas` | Float32 | `car_serial.py`, from ESP32 telemetry | 20 Hz (recorded from 2026-12-03; not in older bags) | **Measured** steering-wheel angle from the car's CAN bus (0x002), degrees (+ = right turn). Used by the BEV path box. |
| `/dbw/engaged` | Bool | `car_serial.py`, from ESP32 telemetry | 20 Hz | `true` = the DBW relays are actually ON. This is the real hardware state, not a request. |
| `/dbw/state` | String | `car_serial.py` | 20 Hz | ESP32 mode: `SAFE` (manual), `DBW` (engaged) or `TRIP` (a fault or driver override dropped it). |
| `/dbw/status` | String | `car_serial.py` | 2 Hz | The ESP32's full human-readable status line (decoded below). |
| `/dbw/ads_brake_v` | Float32 | `car_serial.py`, from the ADS1115 | **20 Hz** (in the `$T` telemetry, firmware flashed 2026-12-03 or later); older bags 2 Hz (5 Hz engaged) | Driver's brake-pedal sensor signal (AIN0), volts: about 3.43 V at rest, 1.77 V at full press. Used for brake override (trips when it drops > 0.10 V from its value at engage, beyond the expected shift from DBW's own braking). |
| `/dbw/ads_steer_v` | Float32 | `car_serial.py`, from the ADS1115 | Same as above | Power-steering **torque** sensor signal (AIN3), volts: about 2.46 V with no twist, moving toward 2.28 or 2.79 V when the wheel is twisted hard. **Not a position**: flat from −90° to +90° in the bags; for the wheel angle use `/dbw/steering_meas`. While engaged it mostly reflects DBW's own steering (DBW steers by emulating this sensor). Recorded only; the steering override is off (`STEER_OVR_ENABLED 0`). |
| `/dbw/brake_meas` | Float32 | `car_serial.py` (`BrakePedalEstimator`) | Same as `ads_brake_v` (recorded from 2026-12-03) | **Driver's** brake-pedal position, 0 (released) – 1 (full press), from `/dbw/ads_brake_v` (see "Brake pedal position" below). Converted on the PC (the ESP32 sends only the voltage). Not published for ADS glitches or during the first 0.7 s after engage. |
| `/speed_pid/speed_meas` | Float32 | `speed_pid.py` | 20 Hz | **Measured** ground speed, mph: horizontal speed from `/filter/velocity` (√(x²+y²)). |
| `/speed_pid/u` | Float32 | `speed_pid.py` | 20 Hz | Raw PID output, before pedal shaping: **+ = throttle, − = brake** (−0.3 to +0.2 with the default caps). |

## Ouster lidar

The lidar was not running during the 11-03 run, so these rates are typical values, not measured.

| Topic | Type | Published by | Rate | What it is / units |
|---|---|---|---|---|
| `/ouster/points` | PointCloud2 | Ouster driver | Typically 10 Hz | 3D lidar point cloud, metres, in the sensor frame. By far the largest topic in the bag. |
| `/ouster/imu` | Imu | Ouster driver | Typically about 100 Hz | The lidar's built-in IMU (acceleration and angular rate). |

## Xsens MTi-670 GNSS/INS (`frame_id imu_link`)

| Topic | Type | Rate | What it is / units |
|---|---|---|---|
| `/gnss` | NavSatFix | 4 Hz | **Raw GPS fix**: latitude/longitude (degrees), altitude (m), and a covariance (about 3.8 m² horizontal in the 11-03 bag). |
| `/filter/positionlla` | Vector3Stamped | 100 Hz | **Filtered** position from the Kalman filter, which fuses the IMU and GPS: x = latitude (°), y = longitude (°), z = altitude (m). Smoother and faster than `/gnss`. |
| `/filter/velocity` | Vector3Stamped | 100 Hz | Filtered velocity, m/s, apparently East/North/Up (a sample read x = −0.50, y = 6.56 while driving roughly north at about 14.7 mph). Feeds the speed PID. |
| `/gnss_pose` | PoseStamped | 100 Hz | The same lat/lon/alt as `/filter/positionlla` in `position` (**degrees, not metres**), plus orientation as a quaternion (heading/roll/pitch). |
| `/imu/data` | Imu | Normally 100 Hz (not in the 11-03 bag) | Orientation quaternion, angular velocity (rad/s) and acceleration (m/s²). |

## BEV (only while `~/data_acquisition/code/CamBEV/run_bev.sh` is running)

The BEV owns the camera devices, so camera images are only in the bag while `run_bev.sh` runs.
Since 2026-12-08 each camera has its own capture thread (`bev_depth/threaded_capture.py`), so the
topics run at the camera's own rate, not the BEV's processing rate (about 8 FPS before, 13 FPS now).
The images are the **raw captures**, published before any detection, depth or drawing: the exact
MJPG bytes the camera sent, stamped at grab time. Nothing is published while no one subscribes; turn
off with `./run_bev.sh --no-publish-cameras`. Adds roughly 3–4 MB/s.

| Topic | Type | Published by | Rate | What it is / units |
|---|---|---|---|---|
| `/bev/camera/left/compressed` | CompressedImage | `run_bev.sh` | 20.9 Hz (measured 2026-12-08) | Left roof camera, raw capture (camera's own MJPG, unannotated), 640×480, stamped at grab, `frame_id camera_left`. Bags before 2026-12-08: about 8.7 Hz, re-encoded JPEG. |
| `/bev/camera/middle/compressed` | CompressedImage | `run_bev.sh` | 25.0 Hz (set to 30; measured indoors 2026-12-08) | Middle (forward) camera, `frame_id camera_middle`. |
| `/bev/camera/right/compressed` | CompressedImage | `run_bev.sh` | 20.9 Hz (measured 2026-12-08) | Right camera, `frame_id camera_right`. |
| `/bev/path_obstacle` | Bool | `run_bev.sh` | One per BEV frame | `true` = a person or vehicle is inside the purple predicted-path box. `route_speed.py` then caps the target at 10 mph. |

## Logs

| Topic | Type | Rate | What it is |
|---|---|---|---|
| `/rosout` | rcl_interfaces/Log | Event-driven (508 in the 11-03 bag) | Every node's log messages, with timestamps, e.g. `route_speed: BEV: object in path -> target capped at 10 mph`, trips and disengage reasons. Useful for finding events. |

## Decoding a `/dbw/status` line

Example:

```
[DBW ] host ok (20063 ok 0 bad)  resp 1.00  tgt +0.0/0.0  ang 15.5 (12652 fr, age 12ms)  err -15.5  u -184.3  acc 0.18 brk 0.00  relays ON
```

| Field | Meaning |
|---|---|
| `[DBW ]` | Mode: `[SAFE]`, `[DBW ]` or `[TRIP]` |
| `host ok (20063 ok 0 bad)` | Command frames from the PC: link OK, good / corrupted counts |
| `resp 1.00` | Steering responsiveness scale |
| `tgt +0.0/0.0` | Steering target the ESP32 is tracking, degrees |
| `ang 15.5` | **Measured** steering-wheel angle from the CAN bus, degrees (+ = right) |
| `(12652 fr, age 12ms)` | CAN steering frames received / age of the latest one |
| `err -15.5` | Steering error (target − measured) |
| `u -184.3` | Steering controller output |
| `acc 0.18 brk 0.00` | Pedal values the ESP32 is actually outputting |
| `relays ON` | DBW relays switched in |

## Brake pedal position (`/dbw/brake_meas`)

The ADS reads brake sensor channel 1 (AIN0 → relay 8), the signal the firmware emulates as
`BRAKE1_0` 3.38 V (0%) → `BRAKE1_100` 1.48 V (100%); the voltage **falls** as the pedal is pressed.
The real pedal only reaches **1.77 V** at full press (measured below), so the mapping uses 1.77 V.

```
pos = clip( (V_rest − V) / (V_rest − 1.77) , 0, 1 )      V < 1.0 V (glitch, reads 0.0) → no value

V_rest = 3.43 V                                   while disengaged (measured 3.426 V)
V_rest = mean of the samples 0.2–0.7 s after engage  while the relays are ON (reads 3.28–3.37 V, foot off)
```

| V (disengaged) | 3.43 | 3.33 | 3.20 | 3.00 | 2.75 | 2.25 | 1.77 |
|---|---|---|---|---|---|---|---|
| Pedal position | 0 | 0.06 | 0.14 | 0.26 | 0.41 | 0.71 | 1.0 |

- **Calibration (2026-12-03, `brake_full_cal.py`)**: car READY, Park, disengaged. Rest 3.426 V;
  three full presses 1.766 / 1.765 / 1.769 V → `brake_full_v` 1.77, span 1.66 V.
  Re-measure with `python3 brake_full_cal.py` (needs `car_serial.py --ros` running, disengaged);
  override live with `python3 car_serial.py --ros --ros-args -p brake_full_v:=<V> -p brake_rest_v:=<V>`
  and in the bag script with `--full-v` / `--rest-v`.
- **Driver's pedal only**: DBW's own braking (up to 0.20 tested) barely moves this signal.
- **Checked on old bags**: engaged, foot off → median 0.00, 99% below 0.006; each engaged
  reading above 0.05 was a brake-pedal override (disengage within ~0.5 s).
  Hardest driver press in the bags to 11-03: 0.33.
- **Old bags**: `python3 brake_pedal_from_bag.py [bags]` (ROS sourced) writes
  `<bag>/brake_pedal_pos.csv` (`t_s, stamp_ns, ads_brake_v, engaged, rest_v, pos`) with the same estimator.
- Rate: 20 Hz with firmware from 2026-12-03 (brake voltage added to the `$T` telemetry; the steering
  torque `ads_steer_v` stays 2 Hz in the `[ADS]` line). Older bags: 2 Hz disengaged, 5 Hz engaged.

## Notes for analysis

- **Commanded vs. applied:** `/dbw/accel_cmd` and `/dbw/brake_cmd` are what the PC asked for. The `acc`/`brk`
  fields in `/dbw/status`, together with `/dbw/engaged`, show what the ESP32 actually applied.
- **Steering angle:** bags recorded before 2026-12-03 do not have `/dbw/steering_meas`; in
  those, the only measured angle is the 2 Hz `ang` field in `/dbw/status`.
- **Pedal feedback:** there is no throttle-position feedback; for the brake, only the driver's
  pedal position (`/dbw/brake_meas`) is measured, not the braking DBW applies.
- **Timestamps:** Xsens messages carry the sensor's UTC time in their header, while the DBW topics
  (std_msgs, no header) only have the bag's receive time.
