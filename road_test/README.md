# Road test (drive-by-wire) scripts

A copy of the road test files that the GUI's **Road test** tab runs. The live copy is in
`~/Downloads/PS5_Serial` (the GUI and `road_test.sh` use that path). After changing files there,
refresh this copy and commit:

    road_test/sync_from_PS5_Serial.sh && git add road_test && git commit

Start with `ROAD_TEST_INSTRUCTIONS.md`. Main pieces:

| File | Purpose |
|---|---|
| `road_test.sh` | Starts the `dbw` tmux session (Xsens, Ouster, BEV, car_serial, speed_pid, ESP32 status, route_speed, GUI bridge). `road_test.sh start` runs it in the background. |
| `car_serial.py` | ROS 2 bridge to the ESP32 drive-by-wire board over USB serial. |
| `PS5_Serial.ino` | ESP32 firmware. |
| `speed_pid.py` | Speed controller: PID (typed target or route CSV) or manual constant pedal. |
| `route_speed.py` | Feeds target speeds from a GPS route CSV. |
| `dbw_gui_bridge.py` | Socket bridge between the GUI and ROS (engage, disengage, parameters, status). |
| `dbw_console.py`, `dbw_cmds.sh` | Command-line console (e, d, s, ap, bmax, ...). |
| the rest | Calibration and test tools (accel / brake / staircase tests, plotting). |

Not included: recorded data (rosbags, logs, CSVs). The BEV that `road_test.sh` starts is in `../CamBEV/` (`run_bev.sh`).
