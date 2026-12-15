# leafspy_extract.py — LeafSpy log → 20 Hz CSV

`leafspy_extract.py` reads a LeafSpy CSV log (for example
`~/data_acquisition/data/<run>/leafspy/Log_PC552613_261113_00B5B.csv`), keeps a subset of battery and
drive columns, swaps the time column for a Unix timestamp, and resamples
everything to an even 20 Hz grid.

## Recording the LeafSpy log

(Copied from `gui/GUI_README.md`, step 3, Data download.)

LeafSpy Pro on an iPhone records the car's battery, motor and inverter data
over the OBD-II port.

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
  this computer, then bring it into the run with the GUI (Collect data >
  Data control > **3. Data download**):
  - **⬇ Latest from Downloads** finds the newest LeafSpy log in
    `~/Downloads`. It shows the file's name, time and size, and warns if the
    file is more than 12 hours old. Once you confirm, it copies the file into
    `<run>/leafspy/`.
  - **Choose CSV…** lets you pick any file instead.

## Requirements

- Python 3
- `numpy` and `pandas` (already installed on this machine)

## How to run

From any folder:

```bash
# A run folder: reads the one raw log in ~/data_acquisition/data/<run>/leafspy/
python3 ~/data_acquisition/code/leafspy/leafspy_extract.py --run 2026-12-08_test_mixed

# Any log file (output goes next to it)
python3 ~/data_acquisition/code/leafspy/leafspy_extract.py ~/Downloads/Log_XXXX.csv

# Choose the output file, the rate, and the longest gap that gets filled
python3 ~/data_acquisition/code/leafspy/leafspy_extract.py ~/Downloads/Log_XXXX.csv \
    -o my_output.csv --hz 20 --max-gap 2.0
```

`--run` takes a run name (a folder under `~/data_acquisition/data`, or under `$DRIVE_DATA`
if that is set) or the path of a run folder. The `<run>/leafspy/` folder must
hold exactly one raw log; files ending in `_20hz.csv` are ignored.

| Option | Default | Meaning |
|---|---|---|
| `INPUT_CSV` (positional) | none | LeafSpy log to read (give this or `--run`) |
| `--run RUN` | none | Run name or run folder; reads `<run>/leafspy/<log>.csv` |
| `-o`, `--output` | `<input name>_20hz.csv` next to the input | Output CSV path |
| `--hz` | `20` | Output sample rate in Hz |
| `--max-gap` | `2.0` | A pause in logging longer than this many seconds is left empty, not filled |

When it runs, the script prints a summary like this:

```
input : /home/INSPIRE/data_acquisition/data/2026-12-08_test_mixed/leafspy/Log_PC552613_261113_00B5B.csv
        1018 rows over 3376.2 s (median 1.39 Hz), 6 segment(s) after splitting gaps > 2.0s
output: /home/INSPIRE/data_acquisition/data/2026-12-08_test_mixed/leafspy/Log_PC552613_261113_00B5B_20hz.csv
        12195 rows at 20 Hz, 121 columns
```

## What the script does

1. **Timestamp.** It uses LeafSpy's `epoch time` column, which has millisecond
   precision, and writes it out as `timestamp_unix`. The `Date/Time` text
   column only goes to the second, so it is not used.
2. **Resampling to 20 Hz.** LeafSpy logs at an uneven rate, about 1.4 Hz on
   average and not exactly 2 Hz. The script puts the data on an even 0.05 s
   grid, aligned to whole multiples of 0.05 s.
   - Most columns are interpolated in a straight line between the real
     samples on either side.
   - `QC` and `L1/L2` are counters, so they keep their last logged value and
     are never interpolated.
3. **Gaps.** When logging paused for longer than `--max-gap`, the script does
   not make up data for the pause. The output has no rows there, so
   `timestamp_unix` jumps.
4. **Lat/Long.** LeafSpy stores these as degrees plus decimal minutes
   (`35 15.34241`). The script converts them to decimal degrees (`35.2557068`).
5. **Cell voltages (CP1–CP96).** LeafSpy prints a cell as a negative number
   when that cell's balancing shunt is on. The number itself is still the cell
   voltage, so the script writes the absolute value.
6. **Startup zeros.** Each time logging starts or reconnects, LeafSpy writes 0
   for `Pack Volts`, `Pack Amps` and `SOH` until the battery controller (BMS)
   answers. The script treats these as missing and fills them from the nearest
   real samples, so they don't create fake ramps from 0.

## Output columns and units

| Column | Unit | Notes |
|---|---|---|
| `timestamp_unix` | seconds (UTC) | Unix time: seconds since 1970-01-01 00:00:00 UTC, with decimals. Example: `1794549997.5` |
| `Lat` | decimal degrees | Latitude (WGS84); positive is north |
| `Long` | decimal degrees | Longitude (WGS84); negative is west |
| `SOC` | 0.0001 % | Raw battery state of charge from the BMS. Divide by 10000 to get %: `625925` = 62.59 % |
| `SOH` | % | Battery state of health |
| `AHr` | 0.0001 Ah | Battery capacity as the BMS reports it. Divide by 10000 to get Ah: `1495757` = 149.58 Ah |
| `Pack Volts` | V | High-voltage pack voltage |
| `Pack Amps` | A | Pack current. Positive = discharging (driving, accessories); negative = charging or regen |
| `RegenWh` | Wh | Running total of energy recovered by regen on this trip. It is negative and grows more negative as more is recovered |
| `HVolt1` | V | High-voltage reading 1, reported by the car's controllers (not the BMS) |
| `HVolt2` | V | High-voltage reading 2, reported by the car's controllers (not the BMS) |
| `Motor Temp` | °C | Drive motor temperature |
| `Torque Nm` | N·m | Motor torque. Positive = driving; negative = regen |
| `12v Bat Volts` | V | 12 V auxiliary battery voltage |
| `QC` | count | Lifetime number of quick (DC fast) charges |
| `L1/L2` | count | Lifetime number of Level 1 and Level 2 (AC) charges |
| `Ambient` | °F | Outside air temperature as LeafSpy reports it. In this log it stays at 154.4 the whole time, which is not a believable outdoor temperature. Treat it as unsupported on this car and don't use it |
| `Max CP mV` | mV | Highest cell voltage |
| `Min CP mV` | mV | Lowest cell voltage |
| `Avg CP mV` | mV | Average cell voltage |
| `CP mV Diff` | mV | Highest minus lowest cell voltage (cell imbalance) |
| `Pack T1 C` … `Pack T4 C` | °C | Battery pack temperature sensors 1–4 |
| `CP1` … `CP96` | mV | Voltage of each of the 96 cell pairs. Always positive in the output; see step 5 above |

## Things to check

- Most values are interpolated, so a 20 Hz row between two real samples is an
  estimate, not a measurement. The real data underneath is only about 1.4 Hz.
- Some columns, such as `AHr`, `SOH`, `QC` and `L1/L2`, barely change or don't
  change at all during one drive. That is normal.
- `SOC` and `AHr` are left in LeafSpy's raw units in the CSV. Convert them
  using the table above when you analyse the data.
