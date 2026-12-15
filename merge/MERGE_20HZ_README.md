# merge_20hz.py: merge the ROS, comma and LeafSpy 20 Hz files

`merge_20hz.py` combines the three 20 Hz tables into one CSV. Each output row
holds one 0.05 s time step and has a single time column.

| Source  | File                                            | Made by                            | Time column      |
|---------|-------------------------------------------------|------------------------------------|------------------|
| ROS     | `<run>/ros/ros_data_20hz.csv`                            | `ros/run_ros.sh` (`ros_20hz_logger.py`) | `Timestamp`      |
| comma   | `<run>/comma/<route>_export/comma_data_20hz_<dongle>_<route>--<seg>.csv` | `comma/run_comma.sh` (`build_20hz.py`) | `timestamp_unix` |
| LeafSpy | `<run>/leafspy/<LeafSpy log>_20hz.csv`                   | `leafspy/leafspy_extract.py`       | `timestamp_unix` |

`<run>` is a run folder under `~/data_acquisition/data` (or `$DRIVE_DATA`); see
`~/data_acquisition/code/README.md`.

All time columns are Unix seconds (UTC).

## Requirements

Python 3 with `numpy` and `pandas`. Both are already installed on this PC.

## Two modes

### 1. Real time (default): files recorded on the same drive

```bash
python3 merge_20hz.py --run <run>
python3 merge_20hz.py --ros R.csv --comma C.csv --leafspy L.csv -o merged.csv
```

1. Each file's timestamps are rounded to the nearest 0.05 s. The sources sit a
   few ms apart (for example, comma rows land on x.x45 / x.x95 s), so a row
   moves by at most 25 ms.
2. **Start** is the latest start of the three files. **End** is the earliest end.
3. The output has one row every 0.05 s from start to end, and each source's
   row for that time.
4. If a source has a gap inside the window (its logger dropped out), its
   cells are left empty for those rows and the script prints how many rows
   are affected.
5. If the files do not overlap in time at all, the script stops with an error
   and writes nothing.

No timestamps are shifted, and no values are changed or interpolated.

Example output:

```
window   2026-12-08 19:18:13.40 (start of leafspy) -> 2026-12-08 19:18:47.45 (end of ros) UTC, 34.05 s
  WARNING: leafspy has no row for 573 of 682 times in the window (gap in its log); its cells are empty there

wrote .../merged_data_20hz.csv
  682 rows x 224 cols (1 + 46 + 57 + 120)
```

### 2. `--shift-to-ros`: test files recorded at different times

The current test files come from three different days:

| File | Recorded |
|---|---|
| comma | 2026-08-29 |
| LeafSpy | 2026-11-13 |
| ROS test4 | 2026-12-08 |

Because they share no time, they are lined up by row instead:

```bash
python3 merge_20hz.py --run 2026-12-08_test_mixed --shift-to-ros
python3 merge_20hz.py --run 2026-12-08_test_mixed --shift-to-ros --leafspy-start 549
```

- The ROS file sets the number of rows (N = 782 for test4) and the time base.
- N rows of the comma and LeafSpy files are used, starting at
  `--comma-start` / `--leafspy-start` (default row 0). Row *i* of each file
  gets the ROS time of row *i*. This is the same as shifting each file so its
  first row starts at the ROS start time.
- Gaps inside a selected block are closed by this alignment, and the script
  prints a warning for each one. LeafSpy rows 0–781 contain three gaps:
  36.75 s after row 108, 3.35 s after row 226 and 8.95 s after row 548. Rows
  549–3379 have no gaps, so `--leafspy-start 549` gives a continuous block.

`~/data_acquisition/data/2026-12-08_test_mixed/merged_data_20hz.csv` (782 rows × 224
columns) was made with `--shift-to-ros`.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--run RUN` | none | Run name (folder under `~/data_acquisition/data`) or run folder path. Sets the defaults below. |
| `--ros PATH` | `<run>/ros/ros_data_20hz.csv` | ROS 20 Hz file |
| `--comma PATH` | `<run>/comma/*/comma_data_20hz_*.csv` | comma 20 Hz file. If the pattern matches more than one file (several routes in one run), the script stops and lists them; pick one with `--comma`. |
| `--leafspy PATH` | `<run>/leafspy/*_20hz.csv` | LeafSpy 20 Hz file |
| `--shift-to-ros` | off | Use test mode (row-by-row, shifted to the ROS start) |
| `--comma-start N` | 0 | First comma row to use; `--shift-to-ros` only |
| `--leafspy-start N` | 0 | First LeafSpy row to use; `--shift-to-ros` only |
| `-o, --output PATH` | `<run>/merged_data_20hz.csv` | Output CSV. An existing file is overwritten. |

Without `--run`, all three input files and `-o` must be given.

## Output columns

```
timestamp_unix, ros/..., comma/..., leafspy/...
```

| Columns | Count | Contents |
|---|---|---|
| `timestamp_unix` | 1 | Merged time, Unix seconds (UTC), 0.05 s steps. In the default mode this is real time. With `--shift-to-ros` it is the ROS time. |
| `ros/...` | 46 | Every column of `ros_data_20hz.csv` except `Timestamp`, for example `ros/bev/camera/left/compressed`, `ros/dbw/state`, `ros/imu/data/orientation/w`. |
| `comma/...` | 57 | Every column of the comma file except `timestamp_unix`, for example `comma/t_rel_s`, `comma/v_ego_mps`, `comma/narrow_frame`. |
| `leafspy/...` | 120 | Every column of the LeafSpy file except `timestamp_unix`, for example `leafspy/Lat`, `leafspy/SOC`, `leafspy/CP1`. |

The counts are for the current files.

- **Prefixes:** each column gets its source as a prefix (`ros/`, `comma/`,
  `leafspy/`), and a leading `/` in ROS topic names is dropped
  (`/dbw/state` becomes `ros/dbw/state`).
- **Units:** values and units are unchanged from the source files. See
  `LEAFSPY_EXTRACT_README.md` for the LeafSpy units, `ROSBAG_TOPICS.md` for
  the ROS topics, and `replay-and-20hz-columns.md` (next to `build_20hz.py`)
  for the comma columns.
- **Comma clocks:** `comma/t_rel_s` and `comma/log_mono_ns` are the comma
  file's own clocks. They are not shifted.
- **Camera frames:** the source files store image paths relative to their
  own folder. The script converts them to absolute paths, so they still open
  from the merged file:
  - ROS: `ros/bev/camera/{left,middle,right}/compressed`
  - comma: `comma/narrow_frame`, `comma/wide_frame`, `comma/driver_monitor_frame`
- **Empty cells:** a cell is empty when the source had no value for that time,
  for example a stale topic or a logger gap.

## Typical workflow for a real drive

1. Record the drive with the ROS bag, LeafSpy and the comma device running at
   the same time.
2. Put the raw files in a run folder and build each 20 Hz file (see
   `~/data_acquisition/code/README.md`):
   ```bash
   ~/data_acquisition/code/ros/run_ros.sh <run>
   python3 ~/data_acquisition/code/leafspy/leafspy_extract.py --run <run>
   ~/data_acquisition/code/comma/run_comma.sh <run>
   ```
3. Merge:
   ```bash
   python3 ~/data_acquisition/code/merge/merge_20hz.py --run <run>
   ```
4. Check the printed window and gap warnings.
