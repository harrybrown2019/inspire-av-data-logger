# INSPIRE AV Data Logger: how to use the GUI

The GUI runs a whole test drive from one window: it starts the car and sensor
software, records the data, collects the LeafSpy and comma logs, turns them
into one 20 Hz table, and lets you look at the result.

- The code is in `~/data_acquisition/code/gui/`. The rest of the pipeline is
  described in `~/data_acquisition/code/README.md`.
- Each drive's data goes in its own folder, `~/data_acquisition/data/<run>/`.

## Starting it

- Double-click **INSPIRE AV Data Logger** on the desktop. The same entry is in
  the app menu.
- Or, from a terminal: `~/data_acquisition/code/gui/run_gui.sh`

The window opens maximized in a dark theme; the switch in the header changes it
to a light theme.

When started from the icon, the GUI writes its messages to
`~/data_acquisition/gui.log`, and any startup error appears in a dialog.

## Tabs

The header has three tabs: **Collect data**, **View data** (the data viewer,
below) and **Manual**, which opens the user manual
(`docs/INSPIRE_AV_Data_Logger_Manual.pdf`) in the PDF viewer and leaves the
window on the page it was on. Collect data has two sub-tabs, in the header right of the main tabs (hidden on View data):

| Sub-tab | What it shows |
|---|---|
| **Data control** | The cards described in the steps below. |
| **Road test** | The whole road test, without a command line. **▶ Start road test** runs `road_test.sh start`: the `dbw` tmux session (Xsens, Ouster, the BEV, car_serial, speed_pid, ESP32 status, route_speed and the *gui bridge*, `dbw_gui_bridge.py`) in the background. The BEV starts with it. **ROS bag** (first row, so you start the bag before engaging): a **comma clock** status left of Record (green = synced with this PC within 2 s; red = not set yet, e.g. after a boot it reads 2023 until the comma gets the time from the internet, or the comma is not reachable; checked over ssh every 5 s until good, then every 30 s; Messages logs when it turns good). Start the bag only when it is green, or the comma data will not line up with the bag. Then **● Record** / **■ Stop** into `<run>/ros/` of the run picked on the Data control page, with the elapsed time, bag size and how many of the 24 topics are subscribed. **DBW control** has two sub-blocks. **Longitudinal control**: **▶ ENGAGE** (engages at once, no dialog; Messages logs the mode) and **⏻ DISENGAGE** (also F12 anywhere in the GUI), with the ESP32 state badge, speed and driver brake. **Control mode**: **PID speed control** (typed target with **Set target**, or a route CSV with **▶ Start route** / **■ Stop route**; **Create profile ▾** lists the newest recorded bags (run folders and `~/Downloads/PS5_Serial`) and makes the chosen one's route, `route_<bag time>.csv` next to the bag (t_s, lat, lon, speed_mph at 10 Hz from the Xsens `/filter/positionlla` and `/filter/velocity`, with `export_route_csv.py`, about a second), then loads it in the route box; a bag that already has a route just loads it) or **Manual pedal positions** (one constant accelerator *or* brake %, **Apply**, **Release**). **Settings**: accel / brake cap, accel rise, step, hold, kp, ki, then **Apply settings**. **Lateral control**: GPS navigation routes for the comma 3X, whose FrogPilot turns (or changes lanes) within 5 m of the points in a GPS desire CSV (`latitude,longitude,signal`; 1 = turn left, 2 = turn right, 3 / 4 = lane change left / right; see `comma/frogpilot_mods/README.md`). Two tabs. **Load GPS navigation route**: pick a CSV (**Browse…**; it is checked with the comma's own rules and its points counted), pick where it goes on the comma (**/data/gps_desires.csv**, which the comma uses first and which survives a FrogPilot reinstall, or `/data/openpilot/selfdrive/modeld/gps_desires.csv`), then **⇪ Copy to comma** (asks first; over ssh to host `comma`, see `comma/comma3x-ssh.md`). The file it replaces is kept on the comma in `/data/gps_desires_backup/`, the upload is renamed into place only when complete and its checksum is compared. The comma starts using it within 5 s, also while driving. **Check comma** shows which file the comma uses and how many points it has. **Create new GPS navigation route**: pick a comma 20 Hz table (**Recent ▾** lists the newest in the run folders and `~/comma_data`, or **Browse…**), optionally change the window (s of GPS around each turn, 10), min turn (degrees, 40) and yaw-rate threshold (rad/s, 0.12), then **▶ Create route**. It runs `comma/make_gps_desires.py`, which finds turns like `extract_turns.py` (fused yaw rate `angvel_dev_z`) and writes `<run>/gps_routes/gps_desires_<route>.csv` (where the comma has no GPS fix yet, often the first minutes after it boots, the position is taken from the run's `merged_data_20hz.csv`: the Xsens, else LeafSpy; so run Process > Merge first); the turns found go to Messages and the new file is put in the Load tab, ready to copy. It also plots the result (`comma/plot_gps_desires.py`, adapted from `plot_turns.py` / `extract_turns.py`) and opens the plots in a window to judge the quality before copying: **Overview** (the map with each turn's GPS window coloured blue = left / orange = right and the comma's 5 m trigger circle, and yaw rate with the detection threshold, steering angle and speed over the drive with the windows shaded; every real turn should be shaded, nothing else, with the colour matching the steering sign) and **Per turn** (each turn's track coloured by speed, and speed / yaw rate / steering around the turn centre, plus all turns on a common entry heading; jagged tracks mean poor GPS). The PNGs are saved next to the CSV (`…_overview.png`, `…_turns.png`); **Show plots** opens them again for the CSV in the Load tab. **Background processes** shows a status and the last line of each pane (ESP32 status abbreviated). Next to it, one block with two tabs: **Messages** logs every command and reply, ESP32 state changes and pane warnings; **BEV view** shows the BEV inside the GUI; **Speed view** plots, live, the target speed (original: the route's, `/route_speed/raw_target_mph`), the target after the BEV safety cap (what speed_pid gets) and the actual speed (Xsens), over the last 10, 30, 60, 120 or 300 s (History), with the latest values above the plot. With a typed target both targets are that target (the BEV cap applies to routes only). The data come from the gui bridge's state file, sampled 4 times a second (speed: 10 samples a second), and are kept while another tab is shown. **■ Stop road test** closes the whole session after you confirm (car stopped, in Park, disengaged). **Terminal view (debug)** opens the tmux session in a terminal. See `~/Downloads/PS5_Serial/ROAD_TEST_INSTRUCTIONS.md`. |

The BEV window never floats: as soon as `run_bev.sh` opens it, the GUI moves it
into the **BEV view** tab of the Road test tab, next to **Messages** (the right-hand
block; click **Messages** or **BEV view** to switch). With **BEV view** the block takes
two thirds of the width (Background processes one third). The BEV is scaled to fill
the block and keeps its shape: its window is resizable (`multicam_infer.py` makes it
with `WINDOW_NORMAL`) and its dashboard is wide and short: the fused BEV (50 m ahead, 10 m behind) on the left
and the three cameras in a row to its right (`--dashboard-layout side`,
the default; `stacked` puts the BEV under the cameras). When the GUI closes normally it puts the BEV window
back on the desktop (the next GUI start takes it in again). If the GUI is killed
hard, the BEV keeps running (cameras and recording are fine) but its window is
lost: stop and start the BEV to get it back. This needs python-xlib in the GUI's
environment (`.venv/bin/pip install python-xlib`).

## A typical drive, step by step

### 1. Run folder

Pick an existing run, or create a new one. A name that starts with the date
keeps runs in order, for example `2026-12-20_campus_loop`.

The card lists what the run already holds: bags, logs, comma segments, and the
row counts of the 20 Hz and merged files. The **View data** tab at the top of
the window shows the data viewer described below.

### 2. Drive

The card has one button, **road_test**, which opens the **Road test** sub-tab. Everything for the drive is there: starting and
stopping the road test (the BEV starts with it), ROS bag recording, engage /
disengage, the control modes and the background process monitor.

Recording and BEV run in their own processes, so closing the GUI does not stop
them; on close, the GUI asks whether to stop a recording it started. A
recording started outside the GUI is detected and can be stopped from the
Road test sub-tab.

### 3. Data download

- **LeafSpy:** LeafSpy Pro on an iPhone records the car's battery, motor and
  inverter data over the OBD-II port.
  - **Before the first drive (one-time setup):**
    1. Buy **LeafSpy Pro** in the iOS App Store on the iPhone.
    2. Turn the car on and plug the black OBD-II adapter into the car's OBD-II
       port.
    3. Open LeafSpy Pro and set it up:

       | Settings section | Set this |
       |---|---|
       | **Model year** | BMS/MTR/INV |
       | **Logging** | Turn on **Enable data logging**, set the interval to **< 1 sec**, and turn on **Append YYMMDD to line name**, **Enable GPS**, **Always keep GPS active** and **Log cell voltages** |
       | **Dropbox** | Turn on **Enable**, set **Sync interval** to **1 min**, and turn on **Log files**, **Charge & elevation files** and **Trace & error files** |

  - **On every drive:** with the car on and the adapter plugged in, open
    LeafSpy Pro before you start driving and keep it open until the drive
    ends. The log syncs to Dropbox every minute.
  - **After the drive:** download the log from Dropbox into `~/Downloads` on
    this computer, then bring it into the run:
    - **⬇ Latest from Downloads** finds the newest LeafSpy log in
      `~/Downloads`. It shows the file's name, time and size, and warns if the
      file is more than 12 hours old. Once you confirm, it copies the file into
      `<run>/leafspy/`.
    - **Choose CSV…** lets you pick any file instead.
- **comma:** type the route ID (for example
  `2d316dc7e5754b05/0000006f--32629058f9`) and click **Download from comma
  connect**. The segment files are saved in `<run>/comma/realdata/`.
  - Camera videos are on comma connect only after **Upload all files** has been
    used there; the logs upload by themselves over Wi-Fi.
  - A route that isn't public needs a one-time login. Run this in a terminal:
    `cd ~/openpilot && source .venv/bin/activate && python -m openpilot.tools.lib.auth google`

### 4. Process

Tick the steps to run, then start them: **ROS 20 Hz**, **LeafSpy 20 Hz**,
**comma 20 Hz** and **merge**.

- The steps run in order and stop at the first one that fails.
- The merge lines the sources up in real time and keeps the time in which
  they overlap.
- The result is `<run>/merged_data_20hz.csv`.
- Each job's output appears in the log pane and is also saved in
  `<run>/logs/<job>_<time>.log`. If something fails, look there first.

## Data viewer

The window has two tabs at the top: **Collect data** (the cards above) and
**View data** (the viewer). The viewer is loaded the first time its tab is
opened, with the run picked on the Collect data page; if you pick another run
there later, the viewer switches to it when you go back to its tab. Recording
and processing keep running while you look at data.

It also runs on its own from a terminal:
`~/data_acquisition/code/gui/.venv/bin/python ~/data_acquisition/code/gui/data_viewer.py [run]`

The viewer reads its code only when its tab is first opened. After the code has
been updated, restart the GUI.

### Choosing what to look at

- **Run** and **File:** pick a run, then one of its files: ROS 20 Hz, comma
  20 Hz, LeafSpy 20 Hz, the raw LeafSpy log, or the merged file. **Open
  folder** (next to File) opens the folder that holds the selected file in
  the file manager, e.g. the run folder for `merged_data_20hz.csv`.
- **choose signals ▾** (the blue button on the third row) opens a list you can
  search. Click a row to tick or untick it, up to 12 signals. The chosen
  signals appear as coloured chips beside the button.
- **Layout:**
  - **Separate panels** gives one plot per signal, each with min, max and mean.
  - **One panel** draws all the signals in one plot.
- **Time axis:** **Clock (US Central)** or **Seconds from start**.
- **Switching between plots and camera images:** the large bottom area shows
  either the signal plots or the camera images. To switch, use the
  **Bottom area shows** buttons at the top of the window, just left of the GPS
  map: click **Signal plot** for the plots or **Image view** for the six
  camera frames. The highlighted button is the one in use. Switching keeps
  the cursor where it is, so you can look at the plots, switch to the images
  for the same moment, and switch back.

### Plots

| Control | How to use it |
|---|---|
| **Grid** rows × cols | Type the numbers, then press Enter or **Set**. Unused cells show a dashed "empty" box. Leave both blank for one column with one row per signal. If the grid has too few cells, rows are added and a note says so. |
| Moving a plot | Drag a plot by its title (the signal name above it) to any cell. Drop it on an empty cell to move it there, or on another plot to swap the two. A yellow dashed outline shows where it will land. Plots stay where you put them, and each signal keeps its colour. |
| **From / To** | Type a time window in seconds from the start of the file, then press Enter or **Apply**. Every plot zooms to it. Leave From blank for the file start, or To blank for the file end. **Reset view** clears the window. |
| **Pan / Zoom box** | Drag to pan, or drag a box to zoom. The mouse wheel zooms the time axis. From and To follow what you see. |
| **Save PNG** | Saves the plots as a picture. |

- Every plot shares one time axis. The lowest plot in each column shows the
  time labels.
- Each y axis shows the signal's unit.
- Where the logger stopped for more than 1 s, the line breaks instead of
  joining across the gap.

### Cursor and GPS map

A yellow line in every plot and a yellow dot on the GPS map (top right) mark
one moment in the drive.

- **Moving the cursor:**
  - Click or drag inside a plot (with Pan and Zoom box off).
  - Drag the yellow dot along the driving path on the map.
  - Press ← or → to step one row (0.05 s).
- **What the cursor shows:**
  - Where the line crosses each signal, a label gives the value and unit.
  - A yellow tag at the bottom of the line gives the time.
  - The latitude and longitude at that point appear under the map, to 6
    decimals.
- **The map** draws the whole route in grey. The start is green, the end is
  red, and the part inside the From/To window is blue. The caption names the
  GPS source and the track length.

### Image view

To open it, click **Image view** under **Bottom area shows** (top of the window,
left of the GPS map). Click **Signal plot** to go back to the plots.

Six camera frames at the cursor:

- Top row: BEV left, middle and right.
- Bottom row: comma road, wide and driver.

Each caption shows the file name. BEV captions also show how far the photo's
time is from the cursor. "no frame within 0.5 s" means no camera image was
taken near that moment.

- **◀◀ 1 s, ◀ frame, frame ▶, 1 s ▶▶** step through the drive.
- **▶ Play** (or the space bar) plays all six cameras as video from the
  cursor. The map dot follows along.
- **Speed** can be 0.25×, 0.5×, 1×, 2× or 4×, and can change while playing.
  1× is real time; if the computer can't keep up, frames are skipped rather
  than slowed.

## If something goes wrong

- **The icon does nothing:** check `~/data_acquisition/gui.log`.
- **A processing step failed:** open its log in `<run>/logs/`.
- **A desktop icon is missing or untrusted:** copy
  `gui/data_acquisition.desktop` to `~/Desktop/`, then right-click it and
  choose **Allow Launching**.
- **The GUI's Python environment is broken:** recreate it with these two
  commands:
  ```bash
  python3 -m venv ~/data_acquisition/code/gui/.venv
  ~/data_acquisition/code/gui/.venv/bin/pip install customtkinter pillow matplotlib pandas
  ```

## Files in this folder

| File | Purpose |
|---|---|
| `acquisition_gui.py` | The main window. |
| `data_viewer.py` | The data viewer. |
| `x11embed.py` | Moves the BEV window into the Road test tab's BEV view and resizes it there, and back to the desktop on close. |
| `run_gui.sh` | Starts the GUI with its Python environment. |
| `data_acquisition.desktop` | The desktop and app-menu shortcut. |
| `assets/` | The INSPIRE logo and app icons. |
| `.venv/` | The GUI's own Python environment, separate from the system and ROS. |
