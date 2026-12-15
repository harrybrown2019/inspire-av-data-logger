# Replay + the 20 Hz dataset

How to replay a comma route on a PC, and what every column of the 20 Hz table
(`comma_data_20hz_<dongle>_<route>--<seg>.csv`, called `data_20hz.csv` before
2026-12-08) means. Its name comes from `meta.json` (`dongle_id` is saved by
`comma_export.py`); `--out` overrides it.

> **openpilot version.** Written for and verified on **recent upstream master**
> (commit `384de09`, Dec 2026) on 2026-12-08. Master keeps its code under an
> inner `openpilot/` package, so every path below is relative to `~/openpilot`
> and the scripts live in `openpilot/selfdrive/controls/`. Master also renamed
> many cereal services (`livePose` -> `deviceMotion`, `driverEncodeIdx` ->
> `cabinEncodeIdx`, ...). The scripts accept both old and new names, so they
> also still work with v0.9.8. The full rename table is in `CLAUDE.md`.

Pipeline:

```
route (cloud or device)
   -> comma_export.py            per-stream CSVs at native rates + JPEGs
   -> densify_gps.py             gps_20hz.csv   (1 Hz GPS -> 20 Hz position)
   -> build_20hz.py              comma_data_20hz_<dongle>_<route>--<seg>.csv  (one 20 Hz table)
```

---

## 1. Getting a route

### 1a. Make the route readable

Personal routes are **private by default** and `api.comma.ai` returns empty file
lists for them, so every tool fails with "could not find any valid source".

In <https://connect.comma.ai>, open the route and mark it **public** and
**preserved**. After that no credentials are needed at all. Check it worked:

```bash
curl -s "https://api.comma.ai/v1/route/<dongle>|<route>/files" | head -c 200
```

Real `https://commadata2.blob.core.windows.net/...` URLs = readable.
`{"cameras":[],"logs":[],...}` = still private.

The alternative is to log in once, which also works for private routes:

```bash
cd ~/openpilot && .venv/bin/python -m openpilot.tools.lib.auth google
# writes ~/.comma/auth.json
```

### 1b. Route naming

| Context | Form | Example |
| :-- | :-- | :-- |
| connect / API / replay | `<dongle>/<route>` or `<dongle>\|<route>` | `2d316dc7e5754b05/00000003--abd4d49a2a` |
| one segment | append `/<n>` | `.../00000003--abd4d49a2a/0` |
| on the device | route name only, no dongle | `00000003--abd4d49a2a` |

A segment is **1 minute**. A 1-hour drive is ~60 segments; export one segment
first rather than the whole route.

---

## 2. Running the replay

`openpilot/tools/replay/replay` republishes a recorded route onto the cereal message bus,
so every process that normally subscribes to the car sees it as if live. It
streams and caches remote files itself (`Path::download_cache_root()`), so there
is nothing to download by hand.

```bash
cd ~/openpilot
source .venv/bin/activate
export PYTHONPATH=$PWD

# terminal 1 - the publisher
./openpilot/tools/replay/replay --dcam --ecam --no-loop 2d316dc7e5754b05/00000003--abd4d49a2a

# terminal 2 - watch it (optional; the UI is Python on master, not tested here)
python openpilot/selfdrive/ui/ui.py
```

`replay` draws a full-screen terminal UI, so it needs a real terminal (or
`script -qfec "<cmd>" /dev/null` when run from a script). On master `--dcam` and
`--ecam` are aliases for `--cabin` and `--wide-road`.

Useful flags:

| Flag | Meaning |
| :-- | :-- |
| `--ecam` | also publish the wide road camera |
| `--dcam` | also publish the driver camera |
| `--no-vipc` | no video at all (fastest; no frames captured) |
| `--no-loop` | stop at the end instead of restarting |
| `-s, --start <s>` | start N seconds into the route |
| `-x, --playback <n>` | playback speed, e.g. `-x 2` for 2x |
| `-a / -b` | whitelist / blacklist services |
| `-d, --data_dir` | replay from a local directory instead of the cloud. Takes the same `realdata`-style directory as section 3, e.g. `-d /tmp/rd 2d316dc7e5754b05/00000003--abd4d49a2a` |
| `-p, --prefix` | set `OPENPILOT_PREFIX`: a private message bus, see below |

**Isolated test bus.** To replay without touching any other openpilot processes
on the machine, give replay and the collector the same `OPENPILOT_PREFIX`. Create
its directory first, or both abort with *"Messaging failure with carState"*:

```bash
mkdir -p /dev/shm/msgq_test
export OPENPILOT_PREFIX=test        # in BOTH terminals
# ... run replay + collector ...
rm -rf /dev/shm/msgq_test
```

### Collecting while it replays

```bash
# terminal 3
python openpilot/selfdrive/controls/Comma_data_collection_example.py \
    --out ~/data --duration 60 --frames wide,road,driver --fps 0
```

This subscribes with `SubMaster` and writes the same CSV family as
`comma_export.py`, plus `gps_20hz.csv`. Then merge to 20 Hz (section 4).

Measured on master (segment 0 of the route above, 50 s capture): all three
cameras at ~18 fps each (VisionIPC is conflated, so it drops frames under load),
pose ~16 Hz, and **0 of 59 columns empty** in `data_20hz.csv`.

> **Replay only carries what this build's `SERVICE_LIST` defines.** On master
> the fused pose is published as `deviceMotion`, so the live path fills
> `vel_dev_*`, `accel_dev_*`, `angvel_dev_*` and `orient_ned_*`. On openpilot
> 0.9.8 those columns came out **empty** live (17 of 55 columns blank). No build
> publishes `liveLocationKalman`, so there is never geodetic position or NED
> velocity in `pose.csv`; position comes from GPS. For datasets, still prefer the
> offline path below: it is faster than real time and keeps every frame.

---

## 3. Offline export (recommended for datasets)

Faster than real time and keeps every logged message.

**On the device:**

```bash
PY="PYTHONPATH=/data/openpilot /usr/local/venv/bin/python"
eval $PY /data/comma_export.py                       # list routes
eval $PY /data/comma_export.py 00000003--abd4d49a2a \
     --segments 0:0 --narrow --driver --fps 0 --out /data/seg0.zip
```

**From the cloud, no device:** `comma_export.py` reads a `realdata`-style
directory, so materialise one and point `REALDATA` at it. No code changes:

```bash
mkdir -p /tmp/rd/00000003--abd4d49a2a--0 && cd /tmp/rd/00000003--abd4d49a2a--0
# from the /files JSON: logs -> rlog.zst, cameras -> fcamera.hevc,
#                       ecameras -> ecamera.hevc, dcameras -> dcamera.hevc
curl -o rlog.zst      "<logs url>"
curl -o fcamera.hevc  "<cameras url>"
curl -o ecamera.hevc  "<ecameras url>"
curl -o dcamera.hevc  "<dcameras url>"

cd ~/openpilot && source .venv/bin/activate && export PYTHONPATH=$PWD
REALDATA=/tmp/rd python openpilot/selfdrive/controls/comma_export.py \
    00000003--abd4d49a2a --narrow --driver --fps 0 --out ~/seg0.zip
```

Key flags: `--fps 0` keeps **every** frame (the default `--fps 2` is far too
coarse for a 20 Hz grid), `--narrow` adds the road camera, `--driver` adds the
driver camera.

---

## 4. Building the 20 Hz table

```bash
unzip -q seg0.zip -d ~/data/seg0
python openpilot/selfdrive/controls/densify_gps.py ~/data/seg0 --out ~/data/seg0/gps_20hz.csv
python openpilot/selfdrive/controls/build_20hz.py  ~/data/seg0      # -> ~/data/seg0/comma_data_20hz_<dongle>_<route>--<seg>.csv
```

`build_20hz.py` options:

| Flag | Default | Meaning |
| :-- | :-- | :-- |
| `--rate` | 20 | output rate in Hz |
| `--start` / `--duration` | — | cut a window; `--start` is seconds from route start, or a unix timestamp if > 1e6 |
| `--max-gap` | 0.5 | blank a continuous column across gaps longer than this |
| `--hold-max-gap` | 2.0 | same, for zero-order-hold columns |
| `--gps-max-gap` | 2.0 | max gap to interpolate position across |
| `--frame-tol` | 0.05 | max \|dt\| to match a camera frame to a tick |
| `--segments 2:5` | — | inclusive segment range |
| `--copy-images DIR` | — | gather referenced frames into one folder |

### How each column is resampled

| Rule | Applied to | Why |
| :-- | :-- | :-- |
| `linear` | continuous signals | interpolate between neighbouring samples |
| `hold` | `gear`, `steer_pressed`, `standstill` | zero-order hold; interpolating would invent states the car was never in |
| `angle` | `orient_ned_*` | unwrapped, interpolated on the shortest arc, re-wrapped — yaw jumps +pi -> -pi and naive interpolation spikes by ~2pi |
| `nearest` | frame filenames | never interpolated; blank if no frame within `--frame-tol` |

A cell is left **blank** rather than guessed when the neighbouring samples are
further apart than the relevant max-gap. A dropout stays visible.

---

## 5. Conventions

From `openpilot/common/transformations/README.md`:

* **Device / Calibrated frame = [Forward, Right, Down]**, metres.
  `y > 0` is to the **right**, `z > 0` is **down**.
* **NED frame = [North, East, Down]**.
* Euler angles are `[roll, pitch, yaw]` about `[x, y, z]`, always **radians**.
* Curvature is **rad/m** (equivalently 1/m); `+` = turning right.

Verified on route `00000003--abd4d49a2a`:

* `corr(steer_angle_deg, out_curv) = -1.000` -> negative steering angle = positive
  curvature = right turn.
* `yaw_rate ~= v_ego_mps * out_curv` (corr 0.993, median error 0.017 rad/s) —
  a good sanity check that units and signs are consistent.
* `left_lane_y` mean -2.17 m, `right_lane_y` mean +1.39 m — left negative,
  right positive, as expected for y-positive-right.

---

## 6. Column reference

58 columns. Units are the raw cereal units; nothing is rescaled. There is no `seg`
column (removed 2026-12-08): the segment is in the file name (`--<seg>`).

### Time and index

| Column | Unit | Source | Meaning |
| :-- | :-- | :-- | :-- |
| `timestamp_unix` | s | derived | Unix epoch seconds, ms precision. Device boot clock anchored to GPS: `offset = median(gps_unix - log_mono/1e9)`, `t = log_mono_ns/1e9 + offset`. Blank if the route never got a fix. |
| `t_rel_s` | s | derived | seconds from route start; best axis for plotting |
| `log_mono_ns` | ns | `carState` | device boot-monotonic time of the **latest `carState` sample at or before this tick** (zero-order hold), not the tick itself, so its spacing is irregular (measured 5-91 ms). Use `timestamp_unix` / `t_rel_s` as the time axis; for sub-ms work use `log_mono_ns` in the per-stream CSVs. |

### Camera frames

| Column | Unit | Source | Meaning |
| :-- | :-- | :-- | :-- |
| `narrow_frame` | path | `fcamera.hevc` | road camera JPEG, relative to the export dir (`images_narrow/segNNN/<idx>_fid<frameId>.jpg`) |
| `wide_frame` | path | `ecamera.hevc` | wide road camera JPEG (`images/...`) |
| `driver_monitor_frame` | path | `dcamera.hevc` | driver monitoring camera JPEG (`images_driver/...`) |

All three run at 20 Hz. `dcamera.hevc` only exists if the `RecordFront` param was
enabled during the drive (`openpilot/system/loggerd/loggerd.h`); otherwise the column is
empty and cannot be recovered afterwards.

### Vehicle state — `carState`

| Column | Unit | Field | Meaning |
| :-- | :-- | :-- | :-- |
| `v_ego_mps` | m/s | `vEgo` | best estimate of forward speed |
| `a_ego_mps2` | m/s² | `aEgo` | best estimate of longitudinal acceleration |
| `steer_angle_deg` | deg | `steeringAngleDeg` | steering **wheel** angle (not road wheel). `+` = left. Divide by `steerRatio` in `meta.json` for road-wheel angle. |
| `steer_torque_driver` | **raw** | `steeringTorque` | driver-applied torque. **Car-specific units**: `opendbc_repo/opendbc/car/car.capnp` calls it *"Native CAN units"* (older versions: `# TODO: standardize units`). Not Nm; do not compare across platforms. |
| `steer_pressed` | 0/1 | `steeringPressed` | driver is touching the wheel |
| `standstill` | 0/1 | `standstill` | vehicle stopped |
| `gear` | enum | `gearShifter` | `park`, `drive`, `reverse`, `neutral`, `unknown`, ... |

### Position — `gpsLocation` / `gpsLocationExternal`, densified

| Column | Unit | Meaning |
| :-- | :-- | :-- |
| `lat` | deg | WGS84 latitude |
| `lon` | deg | WGS84 longitude |
| `alt_m` | m | altitude above the **WGS84 ellipsoid**, not mean sea level |

Raw GPS is ~1 Hz. `densify_gps.py` dead-reckons NED velocity between fixes and
redistributes the closing error, giving true 20 Hz position that still passes
through every fix. Without it, `build_20hz.py` falls back to interpolating raw
GPS and warns. Blank before the first fix — there is nothing to interpolate from.

### IMU — `accelerometer` / `gyroscope`

| Column | Unit | Meaning |
| :-- | :-- | :-- |
| `accel_x`, `accel_y`, `accel_z` | m/s² | raw accelerometer, device frame. Includes gravity: `accel_x ~ 9.8` at rest because the device is mounted tilted. |
| `gyro_x`, `gyro_y`, `gyro_z` | rad/s | raw gyroscope, device frame |

These are the **raw sensor**, relative to the IMU, not the calibrated frame.

### Lateral control — `carControl` / `carOutput`

| Column | Unit | Field | Meaning |
| :-- | :-- | :-- | :-- |
| `cmd_steer_angle_deg` | deg | `carControl.actuators.steeringAngleDeg` | angle openpilot **asked** for |
| `out_steer_angle_deg` | deg | `carOutput.actuatorsOutput.steeringAngleDeg` | angle actually **sent** to the car after limiting |
| `cmd_curv` | rad/m | `carControl.actuators.curvature` | commanded path curvature; `+` = right |
| `out_curv` | rad/m | `carOutput.actuatorsOutput.curvature` | curvature actually applied |

`cmd` vs `out` is the pair to compare when studying saturation or rate limiting.

### Predicted path — `modelV2`

Interpolated from `position` / `orientation` at fixed look-ahead distances along
`position.x`. Calibrated frame, so `y > 0` = right.

| Column | Unit | Meaning |
| :-- | :-- | :-- |
| `path_y_0m` … `path_y_30m` | m | lateral offset of the predicted path at 0/5/10/15/20/30 m ahead. `+` = path goes right. |
| `path_heading_0m` … `path_heading_30m` | rad | predicted heading (`orientation.z`, yaw) at the same distances. `+` = heading right. |
| `left_lane_y` | m | left lane line lateral offset at x=0 (`laneLines[1].y`), typically negative |
| `right_lane_y` | m | right lane line lateral offset at x=0 (`laneLines[2].y`), typically positive |

Lane centre offset = `(left_lane_y + right_lane_y) / 2`; `0` means centred.

### Vision odometry — `cameraOdometry`

| Column | Unit | Meaning |
| :-- | :-- | :-- |
| `vel_x`, `vel_y`, `vel_z` | m/s | velocity from vision, device frame (x forward) |
| `roll_rate`, `pitch_rate`, `yaw_rate` | rad/s | angular rate about x / y / z. `yaw_rate > 0` = turning right. |

Visual-odometry estimate, independent of the car's own wheel/yaw sensors —
useful as a cross-check.

### Fused pose — `deviceMotion` (master) / `livePose` (older) / `liveLocationKalman`

Kalman-filtered output. `*_dev_*` are in the **device** frame; `orient_ned_*` in
the **NED** frame.

| Column | Unit | Meaning |
| :-- | :-- | :-- |
| `vel_dev_x/y/z` | m/s | filtered velocity, device frame |
| `accel_dev_x/y/z` | m/s² | filtered acceleration, device frame (gravity removed) |
| `angvel_dev_x/y/z` | rad/s | filtered angular velocity, device frame |
| `orient_ned_roll` | rad | roll, NED. Wraps to [-pi, pi]. |
| `orient_ned_pitch` | rad | pitch, NED |
| `orient_ned_yaw` | rad | heading, NED: `0` = north, `+pi/2` = east. Wraps to [-pi, pi]. |

> `orient_ned_yaw` **wraps**. Adjacent rows can legitimately differ by ~2pi at the
> seam. To difference it, wrap first:
> `d = (a1 - a0 + pi) % (2*pi) - pi`.
> `build_20hz.py` already interpolates it on the shortest arc.

---

## 7. Gotchas

* **`--fps 0`** when exporting, or most 20 Hz rows get no image.
* **`driver_monitor_frame` needs `RecordFront`** to have been on *during the drive*.
* **The live/replay path fills the fused-pose columns on master** (via
  `deviceMotion`) but not on openpilot 0.9.8.
* **`log_mono_ns` in `data_20hz.csv` is held, not the tick time.** Use
  `timestamp_unix` / `t_rel_s` as the time axis.
* **`steer_torque_driver` is not Nm** and is not comparable across cars.
* **`alt_m` is ellipsoidal**, ~ -30 m vs MSL in the central US.
* **Position is blank before the first GPS fix** — typically the first few seconds.
* **`timestamp_unix` is GPS-derived**, so it is good to a few ms, not a precision
  time reference. Relative timing within a route is exact (monotonic clock).
* Check `meta.json` for `steerRatio`, `steerActuatorDelay`, `lateralDelay` and the
  measured per-stream sample rates.

---

## 8. Setting this up on another machine (Tier B)

Tier B = you want to **export routes and run replay** on that machine, not just
re-analyse CSVs someone else produced.

### Requirements

| | |
| :-- | :-- |
| OS | Ubuntu 24.04 (verified on a Jetson, aarch64). `tools/setup_dependencies.sh` also handles other apt/dnf/pacman distros and macOS (brew) |
| Python | **>= 3.12.3 and < 3.13** — see `requires-python` in `pyproject.toml`. **3.13 will not work.** |
| Disk | ~3.5 GB for the built repo (~0.7 GB of that is `.venv`), plus route data — ~235 MB raw download and ~400 MB export zip per segment with all three cameras |
| Network | the route must be public+preserved, or log in with `python -m openpilot.tools.lib.auth google` |

### Steps

```bash
# 1. stock upstream clone - no fork needed, nothing to patch
git clone https://github.com/commaai/openpilot.git
cd openpilot
git submodule update --init --recursive

# 2. system packages + python venv (uv sync), LFS files, and an `op` shell alias
#    (tools/ubuntu_setup.sh no longer exists on master)
tools/op.sh setup

# 3. libraries master no longer installs: av (frame extraction), pandas (turn scripts)
source .venv/bin/activate
uv pip install av pandas

# 4. build the C++ bits, including openpilot/tools/replay/replay
export PYTHONPATH=$PWD
scons -j$(nproc)

# 5. copy the scripts in - they must land in the SAME directory
cp /from/old/machine/{build_20hz,densify_gps,comma_export,Comma_data_collection_example}.py \
   openpilot/selfdrive/controls/
```

**Re-run step 3 after any later `uv sync` or `op setup`**: they remove packages
that are not in the lockfile, which includes `av` and `pandas`.

Step 4 is the long one (tens of minutes on a laptop). Skip it only if you will
never run `replay` — `comma_export.py` itself does not need the C++ build, just
the venv.

### Verify the install

```bash
cd ~/openpilot && source .venv/bin/activate && export PYTHONPATH=$PWD

python -c "import capnp, av, numpy, zstandard; from PIL import Image; print('py deps OK')"
python -c "from openpilot.tools.lib.logreader import LogReader; print('LogReader OK')"
python -c "import openpilot.cereal.messaging; from openpilot.cereal.visionipc import VisionStreamType; print('cereal OK')"
ls -l openpilot/tools/replay/replay       # exists only after scons
python openpilot/selfdrive/controls/build_20hz.py --help | head -2
```

All five must pass before an export will work end to end.

### Why nothing needs patching

These four scripts are **additions**, not edits to openpilot. `git status` in a
working setup shows them as untracked (`??`) with **no modified tracked files**.
So a plain upstream clone plus the four files reproduces the whole pipeline —
there is no fork to maintain and no patch to re-apply after `git pull`.

They are coupled to each other though:

```
Comma_data_collection_example.py ──→ comma_export.py ──→ densify_gps.py
build_20hz.py  (independent, stdlib only)
```

`comma_export.py` does `from densify_gps import ...` and the collector does
`from comma_export import ...`, both by plain module name — so all four must sit
in one directory. `openpilot/selfdrive/controls/` is that directory (it was
`selfdrive/controls/` before master moved code into the `openpilot/` package).

### Gotchas specific to a fresh machine

* **Python 3.13 is rejected.** `uv` will refuse to sync. Use 3.12 (>= 3.12.3).
* **master does not install `av` or `pandas`.** Pillow still comes in via
  matplotlib. Without `av`, `comma_export.py` prints *"image libs missing; rerun
  with --no-images"* and extracts no frames while the CSVs look fine. Install
  both with `uv pip install av pandas` (setup step 3).
* **Without `scons` there is no `replay` binary** — it is C++, not Python.
* **Route access does not travel with the files.** Each machine needs either a
  public+preserved route or its own `~/.comma/auth.json`.
* **Watch for renamed messages.** `comma_export.py` decodes logs with whatever
  `cereal` schema the local clone defines. A newer clone can rename messages
  (master did: `livePose` -> `deviceMotion` and others, see `CLAUDE.md`), and an
  unhandled rename shows up as unexpectedly empty columns, e.g. `pose=0` or
  `driver=0` in the export summary. Run `comma_export.py --probe <route>` first —
  it prints exactly which services that build has and which ones the script uses.
