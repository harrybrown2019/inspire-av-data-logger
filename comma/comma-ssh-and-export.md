# SSH into a comma device and export camera + speed + steering + GPS

End-to-end: generate an SSH key, register it on GitHub, enable SSH on the comma,
connect, then run `comma_export.py` to bundle wide-angle camera frames, vehicle
speed, steering angle, and GPS into one `.zip`.

Verified on a **comma four**, openpilot **0.11.1** / AGNOS **18.4**, from macOS,
2026-09-01.

> **Update 2026-12-08: `comma_export.py` was ported to openpilot master.** This
> doc runs the script **on the device**, with the device's own openpilot, so the
> PC's openpilot version does not matter here. But the script itself changed: it
> now also accepts master's renamed messages (`livePose` -> `deviceMotion`,
> `driverEncodeIdx` -> `cabinEncodeIdx`, ... — the table is in `CLAUDE.md`) and
> still reads the old names. **Copy the new version to the device** (step 5)
> before your next export. On the PC it was re-verified against a route recorded
> on openpilot 0.11.1 / `release-tizi` / AGNOS 18.4
> (`2d316dc7e5754b05/00000003--abd4d49a2a`, segment 0).

> **openpilot vs sunnypilot / other forks.** The script only reads *upstream*
> cereal messages (`carState`, `gpsLocationExternal` / `gpsLocation`,
> `wideRoadCameraState`, `wideRoadEncodeIdx`) and auto-adapts to whichever the
> running build logs. Forks like sunnypilot *add* messages but don't remove
> these, use the same `/data/openpilot` path and the same AGNOS Python, so it
> works unchanged. On any unfamiliar build, run `--probe` first (step 6a) to
> confirm the fields are there before a long export. If a device ever runs a
> build with master's renamed messages, the script reads those too.

> **sunnypilot `hkg-angle-steering-2025` (comma 3X, AGNOS 19.6) — verified 2026-09-01.**
> All needed cereal fields present (`carState`, GPS, `wideRoadEncodeIdx`). Two
> quirks handled: (a) the venv is **read-only and has no PyAV**, so image
> extraction needs `av` installed once to a writable dir —
> `/usr/local/venv/bin/python -m pip install --target /data/pyextra av` — and the
> script auto-adds `/data/pyextra` to its path so the run command is unchanged;
> (b) `cereal` is namespaced as `openpilot.cereal` here, but the script never
> imports it directly, so no effect. A reinstall changes the device IP — update
> `HostName` in `~/.ssh/config` (was .92, now .85) and run `ssh-keygen -R <old-ip>`.

> **Why GitHub?** The comma has no password login. It authorizes SSH by
> downloading the public keys from `https://github.com/<username>.keys` for the
> GitHub username you enter in its settings. So the key must live on your GitHub
> account, and only a machine holding the matching private key can log in.

---

## 1. Generate a dedicated SSH key (on your computer)

```sh
ssh-keygen -t ed25519 -C "github-comma-$(date +%Y%m%d)" -f ~/.ssh/id_ed25519_comma -N ""
```

- `-t ed25519` — modern key type comma expects.
- `-f ~/.ssh/id_ed25519_comma` — separate file so it doesn't collide with keys
  you already use.
- `-N ""` — no passphrase (convenient for a device key). To protect it with a
  passphrase, drop `-N ""` and you'll be prompted; you'll then want `ssh-agent`.

This writes:

| File | What it is | Share it? |
|---|---|---|
| `~/.ssh/id_ed25519_comma` | **private** key | **never** |
| `~/.ssh/id_ed25519_comma.pub` | public key | yes — goes on GitHub |

Print the public key (copy the whole line):

```sh
cat ~/.ssh/id_ed25519_comma.pub
# on macOS, also copy it to the clipboard:
pbcopy < ~/.ssh/id_ed25519_comma.pub
```

---

## 2. Add the public key to GitHub

1. Open <https://github.com/settings/ssh/new>
2. **Title:** `comma` (any label)
3. **Key type:** `Authentication Key`
4. **Key:** paste the contents of `id_ed25519_comma.pub`
5. **Add SSH key**

Verify GitHub now serves it (replace `<username>`; the raw list is public):

```sh
curl -s https://github.com/<username>.keys
```

You should see the `ssh-ed25519 AAAA…` line matching your `.pub` file.
Confirm the key authenticates:

```sh
ssh -o IdentitiesOnly=yes -i ~/.ssh/id_ed25519_comma -T git@github.com
# -> "Hi <username>! You've successfully authenticated, ..."
```

---

## 3. Enable SSH on the comma

On the device screen:

1. **Settings → Developer** (toggle **Developer** on first if the section is hidden).
2. **Enable SSH** → **ON**.
3. **SSH Key** row:
   - If a username is already shown, tap **REMOVE**.
   - Tap **ADD**, type your **GitHub username** exactly (case-sensitive), confirm.

> **Key gotcha:** the comma fetches your `.keys` **once**, at the moment you add
> the username. If you added the username *before* the key existed on GitHub (or
> changed anything on GitHub), it's holding a stale list. Fix: **REMOVE the
> username and re-ADD it** to force a fresh download. The device must have real
> internet (Wi-Fi or LTE) at that moment — a LAN with no internet makes the
> fetch fail silently and you'll get `Permission denied (publickey)`.
> If it still won't connect, reboot the device after re-adding the username.

Find the device IP: **Settings → Network** → tap your Wi-Fi network → note the IP
(e.g. `192.168.1.92`). Your computer must be on the same network.

---

## 4. Connect

```sh
ssh -i ~/.ssh/id_ed25519_comma comma@<device-ip>
```

The login user is **`comma`**. On first connect, accept the host key (type
`yes`).

### Optional: a `ssh comma` shortcut

Add to `~/.ssh/config` (create it, then `chmod 600 ~/.ssh/config`):

```
Host comma
    HostName 192.168.1.92
    User comma
    IdentityFile ~/.ssh/id_ed25519_comma
    IdentitiesOnly yes
```

Now just:

```sh
ssh comma
```

If the device's IP changes later (new DHCP lease), update `HostName` — or reserve
a static IP on your router.

### Troubleshoot `Permission denied (publickey)`

```sh
ssh -v -o IdentitiesOnly=yes -i ~/.ssh/id_ed25519_comma comma@<ip> 2>&1 \
  | grep -Ei 'offer|accept|denied|authentications that can continue'
```

- `Offering public key … Permanently added` then denied → the device's
  `authorized_keys` doesn't have your key: redo the **REMOVE / re-ADD username**
  step in §3 with the device online.
- Can't reach the host at all → wrong IP or not on the same network.

---

## 5. Copy the export script to the device

From your computer (the file `comma_export.py` sits next to this doc; on the
Ubuntu PC that is `~/openpilot/openpilot/selfdrive/controls/`):

```sh
scp comma_export.py comma:/data/          # with the ssh-config shortcut
# or without it:
scp -i ~/.ssh/id_ed25519_comma comma_export.py comma@<device-ip>:/data/
```

---

## 6. Run the export (on the device)

`ssh comma` in, then:

> **Use openpilot's Python.** The device's bare `python3` has **no `capnp`** and
> will fail with `ModuleNotFoundError: No module named 'capnp'`. openpilot's
> interpreter is `/usr/local/venv/bin/python` with `PYTHONPATH=/data/openpilot`.

```sh
# handy alias for the session
PY="PYTHONPATH=/data/openpilot /usr/local/venv/bin/python"

# list available routes (newest last)
eval $PY /data/comma_export.py
```

```
00000005--b1bc060384                17 seg  last 2026-08-17 23:46
00000006--2d712f6c9d                14 seg  last 2026-08-18 00:00
00000007--edd7b71862                 4 seg  last 2026-08-19 14:40
```

### 6a. Probe first (recommended on sunnypilot / any unfamiliar build)

Confirms the software logs the messages the script needs, before you commit to a
15-minute export. With no route argument it inspects the **newest** route:

```sh
eval $PY /data/comma_export.py --probe
```

It prints every logged service and, for `carState` / the GPS message /
`wideRoadCameraState` / `wideRoadEncodeIdx`, the exact field names. What you want
to see:

- `GPS message : gpsLocationExternal` (or `gpsLocation` — either is fine; blank
  means no GPS was logged and lat/lon columns will be empty)
- `carState : [... 'steeringAngleDeg' ... 'vEgo' ...]`
- `wideRoadEncodeIdx : [... 'segmentId' ... 'timestampSof' ...]`

Missing `steeringTorqueEps` / `vEgoCluster` / `vCruise` on an older fork is
harmless — the script fills those columns blank instead of crashing.

### 6b. Export

All segments, 2 wide-cam frames per second, frames scaled to 960 px wide:

```sh
eval $PY /data/comma_export.py 00000006--2d712f6c9d --fps 2 --scale 960
```

Output (default): `/data/media/0/00000006--2d712f6c9d_export.zip`

### Options

| Flag | Default | Meaning |
|---|---|---|
| `--minimal` | off | only carstate/gps/wide frames — skip the lateral/imu/pose/model/events CSVs |
| `--narrow` | off | also export road-camera (`fcamera`) frames + `narrow_frames.csv` |
| `--driver` | off | also export driver-camera (`dcamera`) frames + `driver_frames.csv`. Needs `RecordFront` on during the drive, or there is no `dcamera.hevc` |
| `--segments A:B` | all | inclusive segment range, e.g. `--segments 3:7` |
| `--fps F` | `2` | frames per second to keep; `0` = every frame (~20/s) |
| `--scale W` | `0` | resize frames to width `W` px, keep aspect; `0` = native |
| `--quality Q` | `85` | JPEG quality |
| `--no-images` | off | every CSV, but no frame decode (runs in seconds) |
| `--probe` | off | print services + field names for one segment, then exit |
| `--out PATH` | `/data/media/0/<route>_export.zip` | output zip path |

### How long / how big

Raw HEVC has no seek index, so **every frame is decoded even when sampling** —
`--fps` only controls how many are saved, not the runtime.

- **~65 s of wall time per 60 s segment.** A 14-segment route ≈ 15 min.
- `--no-images` finishes in seconds.
- Approx zip size for a 14-segment route: `--fps 1` ≈ 50 MB, `--fps 2` ≈ 100 MB,
  `--fps 0` ≈ 1 GB. `/data` has plenty of free space (~79 GB).
- With all three cameras at native size (`--narrow --driver --fps 0`) it is far
  bigger: measured **~400 MB per segment** zip, and ~94 s per segment on the
  Ubuntu PC (Jetson, offline from downloaded files).

> **Running on a PC instead** (downloaded segment files + `REALDATA`, see
> `replay-and-20hz-columns.md` section 3): `meta.json`'s `software_version`,
> `git_branch` and `agnos_version` come out **blank**, because the script reads
> them from the device's own files (`/data/openpilot/...`, `$AGNOS_VERSION`), not
> from the log. The recording build is in the rlog's `initData`
> (`version`, `gitBranch`, `osVersion`).

---

## 7. Copy the zip back to your computer

From your computer:

```sh
scp 'comma:/data/media/0/00000006--2d712f6c9d_export.zip' .
# or: scp -i ~/.ssh/id_ed25519_comma comma@<ip>:/data/media/0/<route>_export.zip .
```

---

## 8. What's in the zip

Default is **full mode** — built for analysing lateral control / turning at
intersections. `--minimal` drops back to just carstate + gps + wide frames.

```
meta.json         route, device, branch, measured sample_rates_hz, logged_seconds,
                  slow_params (carParams: steerRatio, steerActuatorDelay,
                  steerControlType, lateralTuning; lateralDelay;
                  lateralTorqueParameters; vehicleParameters: steerRatio,
                  stiffnessFactor, angleOffsetDeg), every service seen
carstate.csv      ~100 Hz  speed, steer angle/rate/offset, driver+EPS torque,
                           yaw rate, per-wheel speed, gear, standstill
lateral.csv       ~100 Hz  the control loop, time-aligned:
                           model desired curv → controller desired/current curv →
                           commanded angle/torque/curv → actuator output →
                           actual angle; lat mode/active/saturated/output/error,
                           EPS torque, driver override, engaged, MADS, lat delay
imu.csv           ~100 Hz  raw accelerometer + gyroscope (device/IMU frame)
pose.csv          ~19 Hz   fused pose: velocity, acceleration, angular velocity
                           (device frame), orientation NED. From livePose
                           (deviceMotion on master); NED velocity, geodetic
                           position and *_ok flags are filled only if the build
                           logs liveLocationKalman*, otherwise blank (0.11.1:
                           blank, measured)
model_path.csv    ~20 Hz   per model frame: desired curv/accel, planned path
                           lateral offset & heading at 0/5/10/15/20/30 m,
                           planned yaw rate, lane offsets, lane-change &
                           lane-turn state, turn-left/right desire probs
long_plan.csv     ~20 Hz   speed/accel plan, shouldStop, source
odometry.csv      ~17 Hz   cameraOdometry velocity + angular rate (vision)
events.csv        event    onroadEvents / onroadEventsSP, one row per event with
                           its true flags — catches steerSaturated,
                           turningIndicatorOn, disengagements during turns
gps.csv           ~1 Hz    raw GPS (gpsLocation, measured on the test route;
                           builds logging gpsLocationExternal may be faster)
wide_frames.csv    --fps   one row per exported wide-cam image, speed/steer/gps joined
images/segNNN/<segId>_fid<frameId>.jpg          wide (ecamera) frames
images_narrow/... + narrow_frames.csv           road (fcamera) frames, with --narrow
images_driver/... + driver_frames.csv           driver (dcamera) frames, with --driver
```

### Sample rates (recorded in `meta.json` → `sample_rates_hz`, printed each run)

| Stream | Rate | Set by |
|---|---|---|
| `carstate.csv`, `lateral.csv`, `imu.csv` | **~100 Hz** — full logged rate | — |
| `pose.csv`, `model_path.csv`, `long_plan.csv`, `odometry.csv` | **~15–20 Hz** — full logged rate (measured ~19 Hz) | — |
| `gps.csv` | **~1 Hz** with `gpsLocation` (measured on the test route) — full logged rate. `densify_gps.py` turns it into 20 Hz position | — |
| `images/` + `wide_frames.csv` rows | **`--fps`, default 2 Hz** (`--fps 0` = every frame ≈ 20 Hz) | `--fps` |

`meta.json`'s `sample_rates_hz._note` is fixed text and still says "gps ~10 Hz";
the measured `gps_csv` value next to it is the real rate.

### For "why does it turn badly at an intersection"

The chain to inspect, all on the same `log_mono_ns` clock:

1. `model_path.csv` — did the **model** plan a tight enough path? (`desired_curv`,
   `path_y_*`, `lane_turn_dir`, `desire_turn_left/right`)
2. `lateral.csv` — did the **controller** command enough to follow it?
   (`desired_curv` vs `current_curv`, `cmd_steer_angle_deg`, `lat_output`,
   `lat_saturated`, `ctrl_desired_angle_deg` vs `actual_steer_angle_deg`)
3. `carstate.csv` / `imu.csv` / `pose.csv` — what the **car actually did**
   (`steer_angle_deg`, `yaw_rate`, lateral accel, `angvel_dev_*`)
4. `events.csv` — did it **give up** mid-turn? (`steerSaturated`, disengage)
5. `long_plan.csv` — was it carrying **too much speed** into the turn?
6. `meta.json` `slow_params` — `steerActuatorDelay`, `lateralDelay`, `steerRatio`
   context for the tune.

### `carstate.csv`

`seg, log_mono_ns, t_wall_unix, v_ego_mps, v_ego_kph, v_ego_raw_mps,
v_ego_cluster_mps, a_ego_mps2, steer_angle_deg, steer_rate_degs,
steer_angle_offset_deg, steer_torque_driver, steer_torque_eps, yaw_rate,
wheel_fl, wheel_fr, wheel_rl, wheel_rr, steer_pressed, standstill, gear,
v_cruise_kph`

### `gps.csv`

`seg, log_mono_ns, t_wall_unix, gps_unix_s, lat, lon, alt_m, speed_mps,
bearing_deg, h_acc_m, v_acc_m, sat_count, has_fix`

### `wide_frames.csv` (and `narrow_frames.csv`)

`seg, frame_id, segment_id, timestamp_sof_ns, timestamp_eof_ns, t_wall_unix,
v_ego_mps, v_ego_kph, steer_angle_deg, lat, lon, image`

- `segment_id` = frame index within that segment's `ecamera.hevc` (from
  `wideRoadEncodeIdx`); it's also the number in the image filename.
- `timestamp_sof_ns` / `_eof_ns` = camera start/end-of-frame on the **monotonic
  boot clock** — same domain as `log_mono_ns`. Not Unix.
- `t_wall_unix` = Unix seconds, derived as `boot_seconds + offset`, where
  `offset` is the median of `gps_unix_s − log_mono_ns/1e9` over every GPS fix in
  the route. Blank if the route never got a GPS fix.
- speed / steering / lat / lon on each frame row are the **nearest** log sample
  to that frame's SOF time.

### Aligning a frame to the exact vehicle state

Match on time in one clock:

- boot clock: frame `timestamp_sof_ns` ↔ `carstate.csv` `log_mono_ns`
- wall clock: frame `t_wall_unix` ↔ `carstate.csv` `t_wall_unix`

`wide_frames.csv` already carries the nearest-sample values; go back to the full
`carstate.csv` / `gps.csv` only if you need interpolation or the full-rate
series around a frame.

---

## Quick reference

```sh
# one-time: key + GitHub + device SSH setup  ..................  §1–§3

# each session:
scp comma_export.py comma:/data/                                  # if updated (it was: 2026-12-08)
ssh comma
PY="PYTHONPATH=/data/openpilot /usr/local/venv/bin/python"
eval $PY /data/comma_export.py                                    # list routes
eval $PY /data/comma_export.py --probe                            # check schema (newest route)
eval $PY /data/comma_export.py <route> --fps 2 --scale 960        # export
exit
scp 'comma:/data/media/0/<route>_export.zip' .                    # retrieve
```
