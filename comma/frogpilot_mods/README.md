# FrogPilot on the comma 3X: our changes, and how to put them back after a reinstall

Pulled from the device and checked on 2026-12-17. To reinstall, install stock
FrogPilot at the version below, then follow [Reinstall](#reinstall). You don't
need a copy of the whole modified FrogPilot: this folder has everything.

SSH setup for the device: [`../comma3x-ssh.md`](../comma3x-ssh.md).

## Version on the device

| | |
|---|---|
| Fork | FrogPilot, `https://github.com/FrogAi/openpilot.git` |
| Branch | `FrogPilot` |
| Commit | `1e23dec6352cef5a36a87be0af7d7a082b7c48a4` "Compile FrogPilot", dated 2026-07-04 |
| GitHub tag for that commit | **`July-4th,-2026`** |
| openpilot base | `0.9.7` (`common/version.h`) |
| AGNOS | `10.1` (`/VERSION`) |
| Driving model selected | `certified-herbalist` (param `Model`), which runs in `classic_modeld` |
| GPS desires running? | yes: the log on 2026-12-17 showed `classic_modeld` with 785 points loaded and a GPS fix |

The `FrogPilot` branch on GitHub has moved on since then (to `2f6c13c` as of
2026-12-17). It gets overwritten, so **install from the tag**, not the branch,
to get the same version.

## What was changed: GPS desires

The change makes the car turn or change lanes at GPS points listed in a CSV
file, the same way it would if the driver used the turn signal.

- `gps_desires.py` (new) loads the CSV and checks the car's GPS position every
  model loop. Within 5 m of a point, it returns that point's signal.
- The three driving-model processes (`modeld.py`, `classic_modeld.py`,
  `tinygrad_modeld.py`) each subscribe to the GPS messages and pass that signal
  to `DesireHelper.update()`. Which process runs depends on the model selected
  in FrogPilot, so all three were changed the same way.
- `desire_helper.py` acts on the signal and keeps FrogPilot's safety checks.

### CSV format

`latitude,longitude,signal`. The signal values are FrogPilot's desire numbers:

| signal | meaning |
|---|---|
| 0 | nothing (row is ignored) |
| 1 | turn left |
| 2 | turn right |
| 3 | lane change left |
| 4 | lane change right |

The first of these files that exists is used:

1. `/data/gps_desires.csv` (outside the openpilot folder, so it survives a reinstall; **not present now**)
2. `/data/openpilot/selfdrive/modeld/gps_desires.csv` (**the one in use**)
3. `/data/openpilot/selfdrive/modeld/2-24.csv` (not present)

The file is checked for changes every 5 s, so you can edit it without a restart.
With no file, or no nonzero signals, the feature is off.

The current `gps_desires.csv` has 785 points: 387 turn-left and 398
turn-right, latitude 35.2550–35.2571, longitude about −97.50 (Norman, OK).

### Behaviour and limits (`gps_desires.py`)

| Setting | Value | Meaning |
|---|---|---|
| `GPS_DESIRE_ENTER_RADIUS` | 5 m | a point triggers within this distance |
| `GPS_DESIRE_EXIT_RADIUS` | 10 m | it stays active until the car is this far away |
| `GPS_DESIRE_COOLDOWN` | 15 s | a released point can't trigger again for this long |
| `GPS_DESIRE_MAX_ACCURACY` | 5 m | fixes with worse reported accuracy are ignored |
| `GPS_DESIRE_MAX_FIX_AGE` | 2.5 s | the GPS fix must be this recent |

Position comes from `liveLocationKalman`, with `gpsLocationExternal` /
`gpsLocation` used for the fix age and accuracy. The comma 3X receiver doesn't
report accuracy, so on this device only the fix and `gpsOK` checks apply. If
anything in `gps_desires.py` throws an error, the feature switches itself off
until openpilot restarts, so it can't stop the driving model. It logs to
cloudlog with the prefix `gps_desires:`.

### Behaviour in `desire_helper.py`

- **Turns (1, 2):** used only when lateral control is active, the car is below
  FrogPilot's minimum lane-change speed and not at a standstill, and the driver
  isn't signalling the other way. They work even when FrogPilot's own "turn
  desires" toggle is off. FrogPilot's own turn desires still respond only to the
  real turn signal.
- **Lane changes (3, 4):** treated like a turn-signal press, so FrogPilot's
  lane-change rules still apply (lane changes toggle, minimum speed, nudgeless,
  lane-change delay, lane width, blind spot). The request is held for
  `max(8 s, lane-change delay + 2 s)` after the car leaves the point, so the
  delay or a blind spot can clear first. It's dropped when the lane change
  starts or is cancelled, and it isn't held if the driver is using the turn
  signal. A GPS lane change is never treated as a turn.

## What's in this folder

| Path | What it is |
|---|---|
| `frogpilot_mods.patch` | `git diff` of the 4 modified files against the stock commit |
| `files/` | the device's copies of the 4 modified files and the 2 new ones, at their paths inside `/data/openpilot` |
| `stock/` | the 4 files before modification, as in the tag (for comparison) |
| `apply_mods.sh` | puts the changes back on a stock install from the Jetson |
| `extras/` | other new files found on the device; **not needed** for a reinstall (see below) |

Modified files (4):

- `selfdrive/modeld/modeld.py`
- `frogpilot/classic_modeld/classic_modeld.py`
- `frogpilot/tinygrad_modeld/tinygrad_modeld.py`
- `selfdrive/controls/lib/desire_helper.py`

New files (2):

- `selfdrive/modeld/gps_desires.py`
- `selfdrive/modeld/gps_desires.csv` (local copy only: it holds GPS positions of real drives, so
  `.gitignore` keeps it out of the GitHub repo; `apply_mods.sh` skips it when it is missing, and a
  route can be loaded afterwards with the GUI's Load GPS navigation route)

### Other new files on the device (in `extras/`, not needed)

- `extras/backups/`: `modeld_stock.py` and `desire_helper_stock.py` are
  **identical to stock**. `modeld_nav.py` and `desire_helper_nav.py` are
  **identical to the current modified** `modeld.py` and `desire_helper.py`.
  They look like hand-made backups and nothing imports them.
- `extras/navd_runtime/`: `navdirections.json` and `CurrentStep.json`, which
  stock FrogPilot's `navd` writes during navigation (into
  `system/manager/`). They're output, not code. Local copy only (route positions; kept out of git).
- `frogpilot/assets/active_theme/` (not copied): links FrogPilot creates for the
  selected theme.

I checked the patch: applied to the 4 files downloaded from GitHub at the tag,
it gives files identical to the device's.

## Reinstall

1. **Install stock FrogPilot at the same version.** On the comma, at the
   install screen choose Custom Software and enter the URL for the tag. FrogPilot
   installs from `installer.comma.ai/<user>/<branch>`, so try
   `installer.comma.ai/FrogAi/July-4th,-2026` first. If the installer refuses a
   tag, install the `FrogPilot` branch, then over SSH:
   ```sh
   cd /data/openpilot
   git fetch origin tag July-4th,-2026 --no-tags
   git checkout -f 1e23dec6352cef5a36a87be0af7d7a082b7c48a4
   sudo reboot
   ```
   **Turn off FrogPilot's automatic updates** in its settings, or it may move to
   a newer version and replace the changed files.
2. **Set up SSH** on the device (Settings → Developer → Enable SSH, SSH Keys →
   add `inspire2026`). See [`../comma3x-ssh.md`](../comma3x-ssh.md). A
   reinstall changes the device's host key, so on the Jetson first run
   `ssh-keygen -R <comma IP>`.
3. **Apply the changes** from the Jetson:
   ```sh
   cd ~/data_acquisition/code/comma/frogpilot_mods
   ./apply_mods.sh --check     # checks the version and the patch, changes nothing
   ./apply_mods.sh             # applies the patch and copies the 2 new files
   ```
4. **Reboot the comma** while parked.
5. **Check it's running.** Re-select the `certified-herbalist` model in FrogPilot
   if it was reset. Then, on the comma, search the logs for the loaded-points
   message:
   ```sh
   ssh comma 'grep -rh "gps_desires" /data/log 2>/dev/null | tail -5'
   ```
   Expected: lines like `gps_desires: loaded 785 point(s) with a nonzero signal from ...`
   and, every minute while driving,
   `gps_desires: status: 785 point(s) from .../gps_desires.csv, GPS fix OK, accuracy not reported`.

### By hand (without the script)

```sh
scp frogpilot_mods.patch files/selfdrive/modeld/gps_desires.py files/selfdrive/modeld/gps_desires.csv comma:/tmp/
ssh comma
cd /data/openpilot
git apply --check /tmp/frogpilot_mods.patch && git apply /tmp/frogpilot_mods.patch
cp /tmp/gps_desires.py /tmp/gps_desires.csv selfdrive/modeld/
git status --short      # should list the 4 modified and 2 new files
sudo reboot
```

### Different FrogPilot version

If you install a newer FrogPilot, the patch may not apply as-is. Try a 3-way
merge:

```sh
ssh comma 'cd /data/openpilot && git fetch origin tag July-4th,-2026 --no-tags && git apply -3 /tmp/frogpilot_mods.patch'
```

If that conflicts, redo the changes by hand. They are small:

1. In each of the 3 model files:
   - add `from openpilot.selfdrive.modeld.gps_desires import GPS_DESIRE_SERVICES, GpsDesires`
   - add `*GPS_DESIRE_SERVICES` to the `SubMaster([...])` list
   - create `gps_desires = GpsDesires()` next to `DH = DesireHelper()`
   - call `gps_signal = gps_desires.update_from_sm(sm)` right after `sm.update(0)`
   - pass `gps_signal=gps_signal` to `DH.update(...)`
2. Copy `files/selfdrive/controls/lib/desire_helper.py` over the new version only
   if that file didn't change upstream (`diff stock/... <new version>`).
   Otherwise apply its section of the patch by hand.

The newer FrogPilot may also have renamed `liveLocationKalman` (openpilot master
replaced it), which `gps_desires.py` needs.

## Making and loading routes

- **Make one:** `comma/make_gps_desires.py <comma_data_20hz_*.csv>`, or the GUI's Road test > DBW control >
  Lateral control > **Create new GPS navigation route** tab. It finds turns from the fused yaw rate like
  `~/Downloads/comma_data_acquisition/extract_turns.py`, with the same defaults, and writes the 20 Hz GPS
  points of a 10 s window around each turn. On route `00000003--abd4d49a2a` it gives the same right-turn
  points as the current `gps_desires.csv` (400 against 398, all within 0.5 m). With `--plot` (the GUI
  always passes it) it also saves quality plots next to the CSV (`plot_gps_desires.py`).
  **`extract_turns.py` labels turns the wrong way round.** `angvel_dev_z` is in the device frame, where z
  points down, so a positive value is a right turn, but it calls that "L". `make_gps_desires.py` uses the
  correct sign (checked against `steer_angle_deg`). The current CSV on the comma has the right signals.
- **Load one:** the **Load GPS navigation route** tab copies a CSV to the comma over ssh, keeps the file it
  replaces in `/data/gps_desires_backup/`, and **Check comma** shows which file the comma uses.

## Suggestion

Move the CSV to `/data/gps_desires.csv`. It takes priority, and it survives a
reinstall because it's outside `/data/openpilot`.
