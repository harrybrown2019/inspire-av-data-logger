# data_acquisition: ROS + comma + LeafSpy → one 20 Hz table per drive

Everything is in `~/data_acquisition/`. The code is in `code/` and the data is
in `data/`, with one folder per drive (a "run"). Every script takes
`--run <name>` and reads and writes only inside `~/data_acquisition/data/<name>/`.

```
~/data_acquisition/code/               code
  comma/    run_comma.sh                export -> unpack -> 20 Hz table (one command)
            fetch_route.py              download a route's files from comma connect
            comma_export.py             rlog/qlog + hevc -> per-stream CSVs + frames (export.zip)
            densify_gps.py              1 Hz GPS -> 20 Hz position (imported by comma_export.py)
            build_20hz.py               export -> comma_data_20hz_<dongle>_<route>--<seg>.csv
            replay-and-20hz-columns.md  comma 20 Hz columns and units
            comma-ssh-and-export.md     getting data off the comma device
  leafspy/  leafspy_extract.py          LeafSpy log -> <log>_20hz.csv
            LEAFSPY_EXTRACT_README.md   columns and units
  ros/      run_ros.sh                  replay the run's rosbag + log it (one command)
            ros_20hz_logger.py          ROS topics -> ros_data_20hz.csv + camera JPEGs
            fake_ouster_imu.py          test only: fake /ouster/imu while the lidar is off
            ROSBAG_TOPICS.md            topics and units
  gui/      run_gui.sh, acquisition_gui.py, data_viewer.py, assets/ (INSPIRE logo, icons)   the GUI below
  merge/    merge_20hz.py               the three 20 Hz files -> merged_data_20hz.csv
            MERGE_20HZ_README.md        merge modes and output columns
  CamBEV/   run_bev.sh                  the live three-camera BEV road_test.sh starts (cameras, fused BEV,
                                        /bev/path_obstacle, /bev/camera/*); README.md has the setup
            bev_depth/                  the BEV code (multicam_infer.py is the live dashboard)
            configs/three_camera_bev_local.yaml   cameras, BEV range, path box
  road_test/  copy of the road test scripts (live copy: ~/Downloads/PS5_Serial)
  docs/     INSPIRE_AV_Data_Logger_Manual.pdf, manual_src/

~/data_acquisition/data/<run>/         data, one folder per drive, e.g. 2026-12-08_test_mixed
  comma/
    realdata/<route>--<seg>/            INPUT: rlog.zst (or qlog), fcamera/ecamera/dcamera.hevc
    <route>_export.zip                  comma_export.py output
    <route>_export/                     unpacked export + comma_data_20hz_*.csv + images*/
  leafspy/
    Log_*.csv                           INPUT: raw LeafSpy log
    Log_*_20hz.csv
  ros/
    rosbag2_*/                          INPUT: the bag from record_bag.sh
    ros_data_20hz.csv
    camera_left/ camera_middle/ camera_right/
  merged_data_20hz.csv
```

`--run` takes a run name (a folder under `~/data_acquisition/data`) or a path
to a run folder. To keep data elsewhere, set `DRIVE_DATA=/path/to/data` for
every script.

## GUI

A step-by-step user guide is in `gui/GUI_README.md`.

Double-click **INSPIRE AV Data Logger** on the desktop. It is also in the
app menu under the same name. From a terminal:

```bash
~/data_acquisition/code/gui/run_gui.sh
```

The GUI uses CustomTkinter, installed in its own virtual environment
(`gui/.venv`) so the system Python and ROS are untouched. `run_gui.sh` and the
icon use that environment automatically. To recreate it:

```bash
python3 -m venv ~/data_acquisition/code/gui/.venv
~/data_acquisition/code/gui/.venv/bin/pip install customtkinter pillow matplotlib pandas
```

The window opens maximized in a dark theme; the switch in the header changes
to the light theme.

When started from the icon, the GUI's output goes to
`~/data_acquisition/gui.log`, and a startup error is shown in a dialog. The
shortcut file is `gui/data_acquisition.desktop`. To reinstall it, copy it to
`~/Desktop/`, then right-click it and choose **Allow Launching**.

One window for the whole drive:

1. **Run folder:** pick a run or create a new one. The window shows what the
   run already holds: bags, logs, segments, and the row counts of its
   20 Hz and merged files.
2. **Drive:**
   - **Open road test terminal** runs `road_test.sh` in a terminal window,
     which starts the `dbw` tmux session or attaches to it if it is already
     running.
   - **DISENGAGE** does what F12 does: it types `d` into the session's
     commands pane.
   - **Close session…** closes the `dbw` session (`road_test.sh kill`). It asks
     for confirmation first; use it only when the car is stopped, in Park and
     disengaged.
   - **Start/Stop BEV** runs `run_bev.sh`. Stop sends Ctrl-C, like pressing
     q/Esc in the BEV window.
   - **Start/Stop recording** runs `record_bag.sh` into `<run>/ros/`. The
     status shows the elapsed time, the bag size and how many of the 24
     topics are subscribed.
3. **Collect:**
   - **⬇ Latest from Downloads** finds the newest LeafSpy log in `~/Downloads` (a CSV whose header has `epoch time` and `SOC`; `*_20hz.csv` files are skipped), shows its name, time and size (with a warning if it is more than 12 hours old) and, once you confirm, copies it into `<run>/leafspy/`. **Choose CSV…** picks any file instead.
   - **Download from comma connect** fetches the route's segment files into
     `<run>/comma/realdata/` with `comma/fetch_route.py`, using the route ID
     typed in the box.
4. **Process:** runs the selected steps in order (ROS 20 Hz, LeafSpy 20 Hz,
   comma 20 Hz, merge) and stops at the first failure. The merge runs on
   real time, or with "shift to ROS start" for test files.

**Data viewer** (**∿ View data** in the Run folder card, or
`gui/.venv/bin/python gui/data_viewer.py [run]`):
- **Run** and **File:** choose a run, then one of its CSV files: ROS 20 Hz,
  comma 20 Hz, LeafSpy 20 Hz, the raw 2 Hz LeafSpy log, or the merged file.
- **Signals:** the blue **choose signals** button (third row, left; the selected signals appear as coloured chips beside it) opens a searchable list; click rows to tick or untick, up to 12. Text
  columns such as camera paths are left out; true/false columns are
  plotted as 1/0.
- **Grid** (plot toolbar): type rows × cols and press Enter or **Set**. A new signal goes into the first free cell; unused cells show a dashed "empty" box, so one signal in a 2 × 2 grid starts in the top-left cell. Blank = automatic (one column, one row per signal). If the grid is too small for the selected signals, rows are added and a note says so; if it shrinks, panels outside it move to free cells. All panels share the time axis; the lowest panel of each column shows it.
- **Move a panel:** drag it by its title (the signal name above it) to any cell: onto an empty cell to move it there, or onto another panel to swap the two. A yellow dashed outline shows where it will go. Panels stay where you put them when you add or remove signals, and each signal keeps its colour. (Clicking inside a panel still moves the cursor.)
- **Layout:** stacked panels on one shared time axis, each with min/max/mean,
  or all signals overlaid in one panel.
- **Time axis:** US Central clock time (CST or CDT, switched automatically) or seconds from the start of the file.
- **Time window:** type **From** and **To** in seconds from the file's first row and press Enter or **Apply**. Every panel zooms to that window and its y axis fits the data inside it. A blank From means the file start; a blank To means the file end. Mouse zoom, pan and scroll update the two boxes. The window is kept when you change signals, layout or time axis. **Reset view** clears it.
- **GPS mini map** (top right): drawn as soon as a file is picked, from `gnss_pose` position x (latitude) and y (longitude). Files without it use comma `lat`/`lon` or LeafSpy `Lat`/`Long`; the raw 2 Hz LeafSpy file has no usable position and shows "no GPS in this file". The track is grey with a green start dot and red end square, and the part inside the From/To time window is blue. The caption gives the source and track length; the yellow line under it is the recorded latitude, longitude of the GPS point at the cursor (6 decimals, about 0.1 m), updated while dragging or playing and also shown in the Image view header. It sits beside the controls, so the plots keep their full size.
- **Cursor:** a yellow dot on the GPS map and a yellow line in every signal panel mark one moment. Where the line crosses each signal, a dot and a label in the signal's colour show its value and unit at that moment (labels flip to the left near the right edge; no label across a logging gap). A yellow tag at the bottom of the line, inside the plot just above the time axis, shows the cursor time (clock time to 0.01 s, or seconds from start). Drag the dot along the driving path (it snaps to the recorded points; where the path passes a spot twice it stays on the pass nearest in time), click or drag in a signal panel (with Pan and Zoom box off), or use ← → to step one 20 Hz row.
- **Bottom area shows** (left of the map): **Signal plot** or **Image view**. Image view shows six frames at the cursor: BEV left, middle and right (top row) and comma road, wide and driver (bottom row). Frames come from the chosen file; cameras it lacks (e.g. in a LeafSpy file) come from the run's ROS and comma 20 Hz files. Each caption gives the file name; BEV captions also give how far the capture time is from the cursor. "no frame within 0.5 s" means no camera image near that moment. Buttons step one frame or one second; **▶ Play** (or the space bar) plays the six cameras as video from the cursor, with **Speed** 0.25×, 0.5×, 1×, 2× or 4× (changeable while playing). Playback follows the clock, so 1× is real time; when drawing can't keep up, frames are skipped rather than slowed (about 16 picture updates per second at 1× on the Jetson). The map dot moves along the path while playing; it stops at the end of the file, and Play there starts again from the beginning.
- **Units:** each panel's y axis shows the signal's unit (from the column tables in the ROS, comma and LeafSpy docs). In one-panel mode the units go in the legend, and on the axis when all signals share one.
- **Gaps:** where a logger stopped (no row for more than 1 s), the line
  breaks instead of joining across the gap.
- **Toolbar:** Reset view, Pan, Zoom box and Save PNG. The mouse wheel zooms
  the time axis.

Every job writes its output to `<run>/logs/<job>_<time>.log` and to the log
pane. Jobs run in their own process session, so closing the window does not
stop a recording or the BEV. On close, the GUI asks whether to stop a
recording it started. A recording or BEV started outside the GUI is detected
and can be stopped from it too.

**comma download access:** a route marked public in connect.comma.ai downloads
without a login. For a private route, log in once (this saves
`~/.comma/auth.json`):
`cd ~/openpilot && source .venv/bin/activate && python -m openpilot.tools.lib.auth google`.
Camera files are available only after "Upload all files" in connect; rlogs
upload by themselves on Wi-Fi.

## Processing a drive

```bash
R=2026-12-20_campus_loop                 # any name; date first keeps runs sorted
mkdir -p ~/data_acquisition/data/$R/{comma/realdata,leafspy,ros}
# copy the inputs (see "Inputs" below), then:

~/data_acquisition/code/ros/run_ros.sh $R                              # 1. ROS (bag replay, real time)
python3 ~/data_acquisition/code/leafspy/leafspy_extract.py --run $R    # 2. LeafSpy
~/data_acquisition/code/comma/run_comma.sh $R <dongle>/<route>        # 3. comma, e.g. 2d316dc7e5754b05/00000003--abd4d49a2a
python3 ~/data_acquisition/code/merge/merge_20hz.py --run $R           # 4. merge (real time)
```

Steps 1–3 are independent and can run in any order. Step 4 prints the common
time window (from the latest start to the earliest end) and warns about any
gaps inside it. It stops with an error if the three files don't overlap in
time.

For test files recorded at different times, use
`merge_20hz.py --run $R --shift-to-ros` instead. See `merge/MERGE_20HZ_README.md`.

### Inputs

| Source | Put here | Where it comes from |
|---|---|---|
| ROS | `<run>/ros/rosbag2_*/` | The bag folder `record_bag.sh` writes during `road_test.sh`. Copy or move it here after the drive. |
| LeafSpy | `<run>/leafspy/Log_*.csv` | The LeafSpy Pro CSV log from the phone. Put exactly one raw log in the folder. |
| comma | `<run>/comma/realdata/<route>--<seg>/` | The segment folders from the device (`/data/media/0/realdata/`) or from comma connect. See `comma/comma-ssh-and-export.md`. |

### Step details

**`ros/run_ros.sh <run> [bag] [--rate R]`**
- Plays the bag at real time (`--rate 1.0` by default; faster can drop camera
  frames).
- Logs it with `ros_20hz_logger.py`, which stops by itself when the bag ends.
- Writes `<run>/ros/ros_data_20hz.csv` and the camera folders.
- The replay runs on isolated ROS domain 77, localhost only, so the replayed
  `/dbw/*` commands can't reach a live `car_serial.py`, which uses the
  default domain 0.
- Needs ROS 2 Jazzy, which the script sources itself.

**`leafspy/leafspy_extract.py --run <run>`**
- Writes `<run>/leafspy/<log>_20hz.csv`.
- Plain `python3` with numpy and pandas.

**`comma/run_comma.sh <run> [route_id] [comma_export options]`**
- Runs `comma_export.py`, unpacks the export, then runs `build_20hz.py`.
- Default export options are `--fps 0 --narrow --driver`, which keep every
  wide, narrow and driver frame.
- `route_id` is the full route ID as comma connect shows it:

  | `route_id` | Exports |
  |---|---|
  | `2d316dc7e5754b05/00000003--abd4d49a2a` | every segment in `realdata/` |
  | `2d316dc7e5754b05/00000003--abd4d49a2a/1` | segment 1 only |
  | `2d316dc7e5754b05/00000003--abd4d49a2a/1:3` | segments 1–3 |

  - `|` may replace the first `/`, for example
    `'2d316dc7e5754b05|00000003--abd4d49a2a'`. Quote it, because `|` is
    special in the shell.
  - The dongle ID may be left out (`00000003--abd4d49a2a`).
  - The whole `route_id` may be left out when `realdata/` holds only one route.
  - When the dongle ID is given, the script checks it against the dongle ID
    stored in the log. On a mismatch it stops with an error and leaves the
    existing output unchanged.
  - Example:
    `./run_comma.sh 2026-12-08_test_mixed 2d316dc7e5754b05/00000003--abd4d49a2a/1`
- Writes `<run>/comma/<route>_export/comma_data_20hz_<dongle>_<route>--<seg>.csv`.
  Frame paths in it are relative to that folder.
- `comma_export.py` needs openpilot's Python:
  - It runs with `~/openpilot/.venv/bin/python` and
    `PYTHONPATH=~/openpilot`. Set `OPENPILOT_DIR` if openpilot is elsewhere.
  - `~/openpilot` must stay where it is. Only the scripts were copied here.
  - `av` and `pandas` were added to that venv by hand. A `uv sync` in
    `~/openpilot` removes them; reinstall with
    `cd ~/openpilot && source .venv/bin/activate && uv pip install av pandas`.
  - `densify_gps.py` must stay in the same folder as `comma_export.py`.
  - `build_20hz.py` and `densify_gps.py` themselves need only plain `python3`.
- If the export was made on the comma device instead, copy its zip to
  `<run>/comma/<route>_export.zip`, then unpack and build it yourself:
  ```bash
  mkdir <run>/comma/<route>_export && (cd <run>/comma/<route>_export && unzip -q ../<route>_export.zip)
  python3 ~/data_acquisition/code/comma/build_20hz.py <run>/comma/<route>_export
  ```

**`merge/merge_20hz.py --run <run>`**
- Finds `<run>/ros/ros_data_20hz.csv`, `<run>/comma/*/comma_data_20hz_*.csv`
  and `<run>/leafspy/*_20hz.csv`.
- Writes `<run>/merged_data_20hz.csv`.

## What stays where it was

- **DBW driving code** (`road_test.sh`, `car_serial.py`, `speed_pid.py`,
  `record_bag.sh`, ...) stays in `~/Downloads/PS5_Serial/`. `road_test.sh`
  starts those scripts by relative name.
- **The BEV** moved from `~/SingleCameBev` (later `~/CamBEV`) to `code/CamBEV/` on 2026-12-16. Its
  Python environment (`CamBEV/.venv`), model weights (`CamBEV/models/`), Depth-Anything-V2
  (`CamBEV/third_party/`) and recorded runs (`CamBEV/runs/`) are on this machine only, not in git;
  `CamBEV/README.md` says how to set them up. Its earlier git history is in
  `~/CamBEV_original_git` and on GitHub (LittleWebCat/SingleCameBev).
- **openpilot** stays in `~/openpilot`. The comma scripts there are the
  originals these were copied from.
- **Older copies** in `~/Downloads/PS5_Serial/`, `~/openpilot/.../controls/`
  and `~/comma_data/` were left untouched. They still work with their old
  default paths. The copies here are the ones to use and edit from now on.

## Test run

`~/data_acquisition/data/2026-12-08_test_mixed/` was built with the steps above from the
earlier test inputs:
- comma route `2d316dc7e5754b05/00000003--abd4d49a2a` segment 1
- LeafSpy `Log_PC552613_261113_00B5B.csv`
- the test4 full-stack rosbag

The comma and LeafSpy 20 Hz tables are identical to the earlier ones. The ROS
table has the same 782 rows and time span. A few rows differ by one camera or
IMU sample, because the earlier table was logged live and this one comes from
the bag replay.

The three sources were recorded on different days, so the merge used
`--shift-to-ros`: 782 rows × 224 columns.
