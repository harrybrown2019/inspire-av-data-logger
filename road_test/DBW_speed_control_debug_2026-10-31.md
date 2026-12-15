# DBW speed-control debugging — 2026-10-31 (morning)

Nissan Leaf (2025 SV Plus) drive-by-wire, ESP32 FabriceBoard + `PS5_Serial.ino`, host `car_serial.py --ros`,
speed controller `speed_pid.py`, console `dbw_console.py`, tmux launcher `road_test.sh`.
All files in `~/Downloads/PS5_Serial/` unless noted. Times are CDT.

This is a record of each question and the answer/finding, in order, followed by a summary of
code changes, open hypotheses and next steps.

---

## Q1. "The PID does not work well. No matter what I change the target speed, it always stays at 7 mph."

**Finding:** the PID output was saturated, so the throttle was pinned at its cap for any target.
- Simulated `speed_pid.py`: for targets ≥ ~10 mph the PID asks 27–38 % throttle, clipped to `accel_max_pct` = 20 %.
  Same throttle → same speed (~7 mph on that road).
- **Bug:** the integrator was clamped to a hard-coded `+0.2`, so at steady state the throttle could never exceed
  20 % even if `amax` was raised.
- Firmware has no speed limiter — accel passes straight through.

**Fix:** integrator now clamped to the live pedal caps (`accel_max_pct/100`, `-brake_max_pct/100`).

---

## Q2. "I increased amax to 40 and it worked only once. After disengage and engage again, speed only stays at 7 mph."

**Finding (from live tmux panes, read-only):**
- The fixed `speed_pid.py` was running; ESP32 showed `acc 0.40` in every engagement — command reached the ESP32.
- It worked once, then a brake-pedal override (TRIP) happened while throttle was at 40 %; after that it never worked.
- Hypothesis at the time: car entered a reduced-power/fail-safe mode. (Not confirmed.)
- Noted: speed control sends no steering, so DBW holds the wheel at 0° and fights the driver if they steer.

---

## Q3. "Recorded the rosbag. No warning light. This time speed control didn't work at all. Check the accel DAC part of PS5_Serial.ino."

**Bags:** `~/rosbag2_2026_10_31-06_10_59`, `~/rosbag2_2026_10_31-06_12_13`.

**Finding:**
- Engaged at 8.6 mph, PID → `acc 0.40` confirmed by ESP32, but the car **decelerated** 9.3 → 7.3 mph
  (as if the pedal were released). After disengage, the driver reached 15.9 mph easily.
- **Firmware accel path is correct and identical to the original `PS5/PS5.ino`:** parse/clamp (l.585) →
  `lrp(ACCEL1_0..100)` / `lrp(ACCEL2_0..100)` → `sendVolt()` → DAC1 ch C/D → relays 6/5 (l.910).
  Same calibration, channels, gain as the gamepad firmware. DAC1 also drives brake, which works.
- Suggested bench measurement of the accel outputs vs chassis ground.

---

## Q4. "Car picks up speed for less than a second then goes back to no-throttle mode." (no bag recorded)

**Finding:** the earlier 06:12 bag at 5 Hz shows exactly that: speed rises ~0.7 mph for ~1 s after engage, then falls
while throttle keeps climbing.
- Side note: `dbw_console.py` crashed (abort, signal 6) at 06:27:07, ~1 s after an engage; the run ended with a
  brake-pedal override.

---

## Q5. "I just recorded another bag." (`~/rosbag2_2026_10_31-06_30_33`)

**Finding:** car accepts DBW throttle for ~1–1.5 s after each engage, then cuts it, and the window shrinks each time:

| engage | start | responded until | peak | then |
|---|---|---|---|---|
| 1 | 0.1 mph | +2.3 s (pedal ≈0.72) | 5.95 mph | falls while pedal → 0.90 |
| 2 | 0.8 mph | +1.5 s | 5.04 mph | falls at 0.90 |
| 3 | 2.0 mph | +1.0 s | 3.15 mph | falls |
| 4 | 1.4 mph | ~0.2 s | 1.74 mph | falls immediately |

- The accel hardware path **can** drive the car (0→6 mph in 1.7 s).
- `amax` was set to **90 %** in this run — safety concern; recommended ≤ 25–30 %.
- Hypothesis at the time: accelerator sensor plausibility check (two-channel mismatch). Not confirmed.

---

## Q6. "I worry the PID raises the voltage too fast. Let me test manual accel commands in a ROS node."

- Wrote `accel_test.py`: open-loop throttle profile (settle at 0 → ramp/step → hold → release), hard cap 0.35,
  aborts on TRIP / relays dropped / speed > vmax / IMU stale / Ctrl-C, refuses to run if another node publishes
  `/dbw/accel`, logs CSV. Dry-run tested against a fake bridge on an isolated ROS domain.
- Noted from the 06:30 bag: the PID had already ramped to ~0.35–0.40 before the relays closed → a step at engage.

## Q7–Q8. "I plan to directly publish accel commands in ROS" / "provide me the command line"

Manual test recipe (with `speed_pid` stopped):
```
# every terminal
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && cd ~/Downloads/PS5_Serial
# keep-alive (car_serial disengages after 0.5 s without any command)
ros2 topic pub -r 20 /dbw/steering_deg std_msgs/msg/Float32 "{data: 0.0}"
# engage: 'e' in the console, or
ros2 topic pub --once -w 1 /dbw/engage std_msgs/msg/Bool "{data: true}"
# one throttle value (held by car_serial until changed / disengage)
ros2 topic pub --once -w 1 /dbw/accel std_msgs/msg/Float32 "{data: 0.15}"
# slow ramp
for a in 0.05 0.10 0.15 0.20; do ros2 topic pub --once -w 1 /dbw/accel std_msgs/msg/Float32 "{data: $a}"; sleep 1; done
```
`--once` takes ~1 s to start; disengage with `d` / F12 / brake pedal, not by publishing 0.

---

## Q9. "Big discovery: manually publishing accel positions, the car responded accordingly. Problem is how the PID publishes / rate too large. Maybe reduce P and I." (not recorded)

**Changes to `speed_pid.py`** (backup `speed_pid.py.bak_0650`):
- Throttle **rate limit**: rises ≤ `accel_rate` (default 0.03 /s), falls ≤ `accel_down_rate` (0.30 /s),
  starts from 0 at every engage, drops to 0 immediately when braking.
- **Anti-windup**: integrator doesn't grow upward while the throttle is held back by the rate limit or cap.
- `p_gain` 0.02 → 0.01 (`i_gain` unchanged 0.02).
- Console commands added (`dbw_console.py`, backup `.bak_0650`): `arate`, `kp`, `ki`.
- Simulated against a fake car: smooth ramp, no engage step; ~30 % overshoot on the crude model.

## Q10. "I finished the test. The car barely moved." (`rosbag2_2026_10_31-06_59_19`)

**Finding:** throttle ramped smoothly 0 → 0.40, confirmed by ESP32, car crept to 0.65 mph then stopped.
→ **Rise rate is NOT the cause.**
- Correlation noticed: in every failing run the wheel was far from 0° and the DBW steering output was saturated
  (fighting the driver). Hypothesis: steering motor current / ground loop offsetting the accel signals.

## Q11–Q12. Separate steering from the pedals

- All 3 relay GPIOs (15, 4, 0) switch together; user has an **external switch in series with the steering relay
  enable** → switch off = steering always manual.
- Checked firmware: every steering trip is already disabled (`TRIP_CAN_FEEDBACK_LOSS 0`, `TRIP_ERR_ABS 0`,
  `TRIP_RUNAWAY 0`, `NONCONV_ENABLED 0`, `STEER_OVR_ENABLED 0`) → **no firmware change needed**; the steering
  output just goes into open relay contacts. Brake-pedal override remains active.

## Q13. "Test done (steering switch off). Car barely moved." (`rosbag2_2026_10_31-07_08_33`)

**Finding:** same failure with steering disconnected → **steering ruled out.**
- Car didn't creep while engaged. (Later explained by e-Pedal — see Q17.)
- Raised a brake-rest hypothesis: firmware `BRAKE1_0 = 3.38 V` vs real pedal rest ~3.43 V.

## Q14–Q16. Plots

- PNG and a GUI viewer (Tk window on display :1): throttle command, measured speed, engaged spans shaded.
- `car_serial.py` now publishes **`/dbw/ads_brake_v`** and **`/dbw/ads_steer_v`** (Float32, V) parsed from the
  firmware's `[ADS]` (2 Hz) and `[ads-dbg]` (5 Hz while engaged) lines. Backup `car_serial.py.bak_ads`.
- Viewer has a third panel for the ADS voltages; falls back to `/filter/velocity` for speed when
  `/speed_pid/v_mph` isn't in the bag.

Viewer:
```
source /opt/ros/jazzy/setup.bash
python3 /tmp/claude-2002/-home-INSPIRE/9ed01bc9-db89-4c9d-bf47-2d66a6f3fd78/scratchpad/plot_dbw_gui.py <bag_folder>
python3 .../plot_dbw_gui.py <bag_folder> --png out.png      # save instead of showing
```
(The viewer lives in a temporary scratchpad folder — copy it into `~/Downloads/PS5_Serial/` if you want to keep it.)

## Q17. Recording with ADS (`rosbag2_2026_10_31-07_17_29`)

| | brake pin (AIN0) | steering pin (AIN3) |
|---|---|---|
| relays off, foot off | 3.430 V | 2.465 V |
| DBW engaged, brake 0 | 3.365–3.368 V | 2.395–2.402 V |
| real brake pressed | 3.07 V | — |

- Both pins step down ~65 mV exactly at relay on/off.
- Wheel stayed within 2.6° of center, steering output tiny — throttle still failed (peaks 0.40 / 0.42 mph).

**User correction:** the car holding / not creeping is **e-Pedal mode**. e-Pedal was also ON during the manual test
that worked, and the same brake offset existed then → **brake-rest offset is not the cause** (still worth
correcting later). Remaining difference between working manual test and failing PID runs is the pedal profile
(held values vs continuous slow ramp), and possibly e-Pedal's pedal map (low pedal = regen/coast region).

## Q18–Q21. Repeat the manual test (`rosbag2_2026_10_31-07_35_30`)

**Finding:** the car didn't move because **DBW was never engaged** — `SAFE`/`relays off` for all 42 s; car_serial log
has no "engage requested". Accel 0.10 and 0.20 were published but not forwarded.
Also missing from that bag: `/filter/velocity` and `/dbw/engaged` (likely a typo in the record command).

---

## Code changes made today

| file | change | backup |
|---|---|---|
| `speed_pid.py` | integrator clamp follows pedal caps | (in `.bak_0650`: has this fix) |
| `speed_pid.py` | throttle rate limit, anti-windup, `p_gain` 0.01, params `accel_rate` / `accel_down_rate` | `speed_pid.py.bak_0650` |
| `dbw_console.py` | commands `arate`, `kp`, `ki` | `dbw_console.py.bak_0650` |
| `car_serial.py` | publishes `/dbw/ads_brake_v`, `/dbw/ads_steer_v` | `car_serial.py.bak_ads` |
| `accel_test.py` | new: open-loop throttle test script | — |
| `PS5_Serial.ino` | **unchanged** | — |

## Status of hypotheses

| hypothesis | status |
|---|---|
| PID integrator capped at 20 % | **fixed** |
| PID rise rate too fast | **ruled out** (slow ramp also fails, 06:59 bag) |
| steering fight / steering current | **ruled out** (steering switch off, 07:08 bag; wheel centered, 07:17 bag) |
| firmware accel DAC path wrong | **ruled out** (same as gamepad firmware; can drive car 0→6 mph) |
| brake rest offset (3.38 vs 3.43 V) | **unlikely** — present during working manual test; e-Pedal explains no-creep |
| e-Pedal pedal map (low pedal = regen/coast) | open — test one PID run with e-Pedal OFF |
| manual (held steps) vs PID (continuous ramp) difference | open — needs a recorded manual run |

## Next steps

1. Repeat the manual test **recorded**, with checks:
   - `ros2 topic hz /filter/velocity` shows a rate.
   - engage and confirm `[DBW ] ... relays ON` **before** sending throttle.
   - record:
     ```
     ros2 bag record /dbw/accel /dbw/status /dbw/state /dbw/engaged /filter/velocity /rosout /dbw/ads_brake_v /dbw/ads_steer_v
     ```
2. Right after, one PID run at the same spot (`amax 40`, `s 10`), same e-Pedal setting; compare side by side.
3. One PID run with **e-Pedal OFF**.
4. Later: correct brake rest calibration (`BRAKE1_0`, `BRAKE2_0`) after measuring both channels at rest;
   steering pin also shows ~67 mV offset when engaged.

## Safety notes

- Keep `amax` ≤ 30–40 % and manual throttle ≤ 0.30 until the throttle behavior is understood.
- Manual `ros2 topic pub` mode has no throttle cap or speed limit; disengage with `d` / F12 / brake.
- Steering keep-alive holds the wheel at 0° while engaged (unless the steering switch is off).
- Flash firmware only with the ignition OFF (GPIO0 is a relay pin); known USB ground-loop issue.
- `dbw_console.py` crashed once (06:27); confirm the prompt is alive before engaging.

---

## Q22. (evening) Manual held steps with `ros2 topic pub -r 20 /dbw/accel ...` 0.1→0.2→0.3→0.4→0.1→0.0; car responded. "Is `-r 20` vs publish-once the cause?" (`rosbag2_2026_10_31-22_07_16`)

**Finding: the bag does not support the publish-rate theory.**
- Each step was a separate `-r 20` burst (20.0 Hz) with **4–6 s gaps of no /dbw/accel at all**
  (0.10 @14.4–17.0 s, 0.20 @21.1–24.5, 0.30 @31.0–37.2, 0.40 @43.5–46.9, 0.10 @51.5–58.4, 0.00 @61.9).
- Through every gap the ESP32 status kept reporting the last value (e.g. `acc 0.20` from 24.5 s to 30.5 s with no
  publisher) → `car_serial.py` latches the value and re-sends it at 50 Hz; it does not expire. No disengage in the log
  (keep-alive on /dbw/steering_deg kept the 0.5 s cmd_timeout satisfied). Engaged continuously 11.5 s → end.
- `speed_pid.py` already publishes /dbw/accel continuously (every `dt` = 30 ms), and the ESP32 confirmed `acc 0.40`
  in the failing PID runs → the PID is not suffering from "publish once" either.
- **/filter/velocity had 0 messages** (subscribed, nothing published) → car response can't be checked from this bag.
- Brake pin 3.365–3.37 V engaged (same offset as before). Steering u saturated (−200) while driver steered ±37°.

**Remaining real difference manual vs PID:** held steps from the first instant vs a slow continuous ramp starting at 0
(and whatever the car's speed/e-Pedal state was at engage). Next: record velocity, then replay the PID's profile by hand
(e.g. ramp with `-r 20` bursts) or run `accel_test.py`, and a PID run at the same spot.

---

## Q23. Manual step test with velocity recorded (`rosbag2_2026_10_31-22_25_23`, also `22_21_20`, `22_22_50`)

**`22_25_23` (clean, /filter/velocity 100 Hz, no gaps):** car followed every held step, no cut-out:

| t (s) | accel | speed |
|---|---|---|
| 11.7–19 | 0.10 | crept 0.2 → 0.5 mph (e-Pedal hold/creep) |
| 19–24.5 | 0.20 | 0.5 → 4.0 mph |
| 24.5–31.6 | 0.30 | 4 → 12.6 mph |
| 31.6–35.7 | 0.40 | 12.6 → 15.2 mph |
| 35.7–40.2 | 0.30 | 15.2 → 17.5 mph |
| 40.2–46.3 | 0.20 | ~17.5 → 16.4 mph (≈ holds speed) |
| 46.3–52.8 | 0.10 | 16.4 → 5 mph (e-Pedal regen) |
| 52.8– | 0.00 | → 0.5 mph |

- **Publish-rate theory disproved:** `-r 20` bursts were very short (0.20 published only 19.40–19.85 s; 0.40 only
  31.5–32.2 s), yet the car kept accelerating for 4–7 s on the held value with no publisher.
- Pedal map (e-Pedal ON): 0.10 ≈ regen/hold, 0.20 ≈ cruise ~17 mph, 0.30–0.40 accelerate.

**`22_21_20`:** steps 0.1→0.2→0.3 also worked (0 → 12 mph), but **/filter/velocity stopped at 30.56 s** and never
resumed (MTi dropout; driver restarted in `22_22_50`). Trip at 60.1 s = brake-pedal override. A dropout would make
`speed_pid` disengage (gps_timeout 0.3 s) — find the MTi cause before closed-loop tests.

**`22_22_50`:** DBW bridge not running; manual driving + MTi/speed_pid restart. Nothing to analyze.

**Remaining hypothesis:** throttle profile — held steps work; PID's continuously changing ramp from 0 fails.
If the next PID run fails, implement a step-and-hold throttle mode in `speed_pid.py` (quantized steps + min hold time).

Record command for the PID run:
```
ros2 bag record /dbw/accel /dbw/brake /dbw/status /dbw/state /dbw/engaged /dbw/steering_deg /filter/velocity /rosout /dbw/ads_brake_v /dbw/ads_steer_v /speed_pid/u /speed_pid/v_mph
```

---

## Q24. PID run, failed again (`rosbag2_2026_10_31-22_35_23`)

- Engaged 4.6 s at 0.17 mph (car held by e-Pedal). PID ramp 0 → 0.46 at ~0.03/s; ESP32 confirmed every value
  (`acc 0.01 … 0.45`). Target 30 mph set at 10 s.
- Car response: at accel 0.08–0.12 (7.2–9 s) speed 0.14 → **0.56 mph** — same as the manual 0.10 step. Then speed
  fell back to 0.16 mph while the throttle kept climbing 0.13 → **0.46** (manual test: 0.20 alone gave 0.5 → 4 mph).
- Most topics stop at ~23.8 s (only the steering keep-alive continues) — nodes/recorder were stopped then.
- Steering u saturated (−210) with wheel at 38° — not the cause: manual run `22_21_20` had wheel 72°, u −260, worked.
- Brake pin 3.36 V, same as the working manual runs. `/dbw/brake` = 0 throughout.

**Pattern across all runs:** held constant values → car accepts throttle; continuously changing value (every PID run,
fast step or slow ramp) → car stops responding after ~1 s of response. Mechanism unknown (not publish rate, not
steering, not brake offset). Firmware writes accel1/accel2 as two sequential DAC writes each loop (l.486–497).

**Next:** decisive test without PID — hand-published slow staircase (small steps every 0.5–1 s), and/or
step-and-hold throttle mode in `speed_pid.py`.

---

## Q25. Staircase test "did not work" (`rosbag2_2026_10_31-22_47_49`)

**The throttle never reached the car — not a valid test.**
- `staircase_test.py` ran 22:48:00–22:48:18 (tmux pane dbw:0.2, after Ctrl-C of speed_pid), engaged since 22:47:54.
- ESP32 status `acc 0.00` the whole run; the recorder never discovered `/dbw/accel` (topic absent from the bag).
  → the script's publisher was never matched by car_serial or the recorder (ROS discovery). Not reproducible
  afterwards: a probe topic and car_serial's /dbw/accel subscription were visible normally at 22:51.
- Env seen at 22:51: tmux nodes LOCALHOST; the steering keep-alive `ros2 topic pub` runs with **SUBNET**
  (other terminal). Mixed settings worked for other topics but should be made consistent.
- Fix: `staircase_test.py` now waits up to 10 s for a matched subscriber (refuses to send otherwise) and prints
  the subscriber count at every step.

---

## Q26. Remove the separate steering keep-alive window

`car_serial.py` disengages after 0.5 s (`cmd_timeout`) without steering/accel/brake. speed_pid publishes
continuously, but manual tests needed `ros2 topic pub -r 20 /dbw/steering_deg 0` in another window (which also ran
with SUBNET discovery while tmux uses LOCALHOST).

**Change** (backups `car_serial.py.bak_hb`, `dbw_console.py.bak_hb`):
- `car_serial.py` subscribes `/dbw/heartbeat` (Bool); True refreshes cmd_timeout only, changes no command.
- `dbw_console.py` publishes `/dbw/heartbeat` True at 20 Hz while it runs (executor thread, independent of typing).
- Console quit/crash → heartbeat stops → disengage within 0.5 s (unless speed_pid is publishing).
- Tested with a fake ESP32 (pty) on ROS domain 77: engage held 6.5 s on heartbeat alone, dropped 0.5 s after the
  console exited; engage with no console dropped after 0.5 s as before.
- Needs restart of car_serial.py and dbw_console.py (parked, disengaged). Stop the old steering keep-alive.

---

## Q27. Staircase test worked (`rosbag2_2026_10_31-23_01_19`; also `23_00_29`)

**`23_01_19`:** heartbeat engage held (no steering keep-alive). Staircase 0.05 → 0.26 in +0.03 steps every 1 s,
then hold 0.26 for 10 s, then 0:

| t (s) | accel | speed |
|---|---|---|
| 6.4 | 0.05 | 0.05 mph |
| 8.5–9.5 | 0.11 → 0.14 | 0.4 → 0.7 mph (e-Pedal region) |
| 10.5–13.5 | 0.17 → 0.26 | 0.8 → 3.0 mph |
| 13.5–23.5 | hold 0.26 | 3.0 → **14.2 mph**, steady ~1.1 mph/s |
| 23.5– | 0 | regen down to ~1 mph |

**Comparison with failed PID run 22:35 — same average ramp rate (~0.03/s), different shape:**
- staircase: value changes once per second in 0.03 jumps → **works**
- PID: value changes every 30 ms by ≤ 0.0009 (no dips, brake 0, no gaps; checked) → **fails** after ~1 s
- → the slow rate is fine; the car rejects a pedal signal that changes every frame. Firmware writes the DAC every
  loop either way (`dacPut` l.476), nothing in firmware depends on changes → behavior is car-side (VCM).

**`23_00_29`:** staircase ran while **not engaged** (SAFE) — no effect on car, but car_serial stored the values and
the ESP32 showed `acc 0.26` while SAFE. **Safety issue:** a non-zero accel published while disengaged is latched
and would be applied at the instant of the next engage. Fix: ignore/zero pedal commands while not engaged, or zero
them on engage.

**Next:** step-and-hold throttle mode in `speed_pid.py` (quantized steps, min hold ~1 s, e.g. 0.03 / 1.0 s like
the staircase); fix the latched-accel-while-disengaged issue in `car_serial.py`.

---

## Q28. speed_pid publish rate → 20 Hz (backup `speed_pid.py.bak_20hz`)

- `dt` default 0.03 → **0.05 s** (control loop and /dbw/accel + /dbw/brake publish at 20 Hz, like `-r 20`).
  Integrator uses dt per tick and the throttle rate limit uses real elapsed time, so gains and `accel_rate`
  keep the same meaning. Override: `--ros-args -p dt:=0.03`.
- Tested on ROS domain 77 with fake velocity/engaged: 20.3 Hz, throttle ramp ~0.03/s as before.
- Note: the value still changes every tick (now every 50 ms instead of 30 ms), so this alone is not expected to
  fix the cut-out (see Q27); the fine-staircase test (`--inc 0.001 --step-s 0.05`) checks exactly this profile.

---

## Q29. PID at 20 Hz and fine staircase both failed → step-and-hold implemented

**Bags:** `rosbag2_2026_10_31-23_15_12` (speed_pid 20 Hz, amax 26, 2 engages), `rosbag2_2026_10_31-23_17_08`
(`staircase_test.py --inc 0.001 --step-s 0.05`, no PID).

| run | profile | result |
|---|---|---|
| 23:01 coarse staircase | +0.03 every 1 s, hold 0.26 | 0 → 14 mph |
| 23:17 fine staircase | +0.001 every 50 ms, hold 0.26 for 10 s | peak 0.43 mph @ ~0.10, then ~0.1 mph |
| 23:15 PID 20 Hz | ramp 0.03/s, hold 0.26 | peak 0.56 mph @ ~0.11, then 0.3–0.4 mph (both engages) |

- **Confirmed without speed_pid:** a finely/continuously rising pedal gets locked out by the car after ~1 s;
  publish rate (20 vs 33 Hz) irrelevant.
- **Latching:** after the lock-out, holding 0.26 for 10 s does NOT recover (coarse run accelerated at 0.26).
  Recovery seems to need disengage (pedal back to rest).

**Changes** (backups `speed_pid.py.bak_step`, `car_serial.py.bak_latch`, `dbw_console.py.bak_step`):
- `speed_pid.py`: step-and-hold output. Params `accel_step` (0.03; 0 = old smooth) and `accel_hold_s` (1.0 s).
  Published throttle jumps by whole steps, at most one change per hold time; full release, braking, cap cut or a
  drop ≥ 2 steps apply at once; reaching `amax` publishes the cap exactly. Internal rate limit/PID unchanged.
- `dbw_console.py`: `astep <x>`, `ahold <s>`.
- `car_serial.py`: steering/accel/brake commands ignored while disengaged (no latching into the next engage).
- Tested end to end (fake ESP32 pty, ROS domain 77): ESP frames 0.03, 0.06 … 0.24, 0.26 at ~1 s intervals;
  overspeed → 0.24 → 0.18 at once, then −0.03 steps; accel 0.3 published while SAFE → 0.000 after engage.

---

## Q30. (2026-11-01) "PID sometimes works, sometimes not" — 7 bags 00:02–00:13

**Only `rosbag2_2026_11_01-00_02_16` has data.** The other six (`00_04_05`, `00_08_04`, `00_08_24`, `00_10_36`,
`00_11_36`, `00_13_02`) contain only the recorder's own /rosout: it never discovered a single topic (same
discovery failure as the 22:47 staircase). tmux session was already closed; those runs can't be recovered.

**`00_02_16` (step-and-hold, amax 26, one engagement 24.0–75.7 s):**

| phase | throttle | speed | |
|---|---|---|---|
| 24–51 s, target 15 | 0.03 steps ≥1 s apart → 0.26 | 0.1 → **16.1 mph** | **worked** |
| 51–57 s, target 10 | released 0.26 → 0.06 | 16 → 9 mph (e-Pedal regen ≈ −2.6 mph/s) | ok |
| 57–75.7 s, target 10/15 | 0.09 → 0.26 in steps ≥1 s apart, then 0.26 held 12 s | 9 → 0.4 mph, ≈ −0.33 mph/s at 0.26 | **locked out** |
| 75.7 s | brake-pedal override | | |

- Every change in the failing phase was ≥ 0.95 s apart — same pattern as the working phase.
  → **step-and-hold alone does not prevent the lock-out.** The Q27/Q29 "per-frame change" conclusion was
  too strong: the coarse staircase and phase 1 worked, but the cause is still unknown and intermittent.
- During lock-out the car decelerates gently (−0.3 mph/s at 0.26), not like pedal 0 (−2.6 mph/s regen) → drive
  torque looks limited/cut rather than the pedal being read as 0. Same signature as the earlier failures
  (car hovering at 0.2–0.5 mph instead of stopping hard).
- Lock-out lasts until disengage (pedal back to rest).
- Brake pin while engaged 3.362–3.371 V in both phases (rest 3.43 V, real press ≈ 3.07 V): the DBW brake
  output sits ~65 mV (~18 % of a moderate press) toward "pressed". Hypothesis to revisit: brake override
  (drive-torque cut when brake + accelerator both seen; typically latched until accelerator released) — would
  explain intermittency, latching, and the torque-limited behavior. Needs brake rest calibration fix
  (`BRAKE1_0` 3.38 V, `BRAKE2_0` 1.48 V; measure both real rest voltages) and a re-test.
- Minor bug: at the cap the published throttle toggles 0.24 ↔ 0.26 every ~1 s (internal value jitters just below
  0.26 → floor to 0.24). Needs hysteresis at the cap.

## Q31 (2026-11-02) — e-Pedal OFF: PID works; brake override "didn't work"

Bags: `rosbag2_2026_11_02-05_20_06` (85 s, data), `rosbag2_2026_11_02-05_26_57` (184 s, **empty** — recorder discovered no topics again).

05_20_06, one engagement 4.4–77.8 s, step-and-hold PID, e-Pedal OFF:
- target 10 → 15 → 10 → 20 → 12: every throttle re-rise worked (3 re-rises after releases, no lock-out). Overshoot ~2–3 mph (15 → 18.2).
- PID now brakes on slow-downs (cmdBrake up to 0.075), giving about −2 mph/s. ADS brake pin barely moves with that small DBW brake (3.367 → 3.361).
- Brake override fired at 77.8 s: first dip 3.326 at 77.28 (delta 0.04, below the 0.10 threshold), trip at 3.225 (delta 0.14) ~0.5 s later.
- **Conclusion: the throttle lock-out is tied to e-Pedal mode.** With e-Pedal off, the same step pattern re-rises fine.

Why the override can be blind (firmware, `PS5_Serial.ino` ~l.757–799):
1. `brakeCmdActive = cmdBrake > 0.05` → the brake check is **skipped entirely while DBW brakes**. With e-Pedal off, the PID brakes on every slow-down, which is exactly when a driver presses the pedal.
2. `settling`: any cmdBrake change > 0.02 per loop (or steering target > 1.0) blanks the check for 400 ms.
3. Light presses (< 0.10 V delta) never trip.
The long-run failure itself is unrecorded, so this is the likely cause, not a proven one.

Workaround with no flash: `bmax 4` keeps cmdBrake ≤ 0.04, so the check stays armed.
Firmware fix (needs a measurement first): replace the skip with a threshold that grows with cmdBrake (BRAKE_OVR_DELTA + k·cmdBrake), measuring the ADS shift vs cmdBrake at 0.05–0.30.

### Q31 fix — brake override "mismatch" check (firmware, not yet flashed)
- `PS5_Serial.ino` (backup `PS5_Serial.ino.bak_ovr`): the `cmdBrake > 0.05` skip is removed. Trip when
  `(baseline − AIN) − expected(cmdBrake) > 0.10` (or AIN rises > 0.10). `expected` is the table
  `BRAKE_EXP_CMD/SHIFT`, peak-held for 400 ms so a lagging release isn't read as a press.
  The settle window is unchanged. Override and `[ads-dbg]` lines now print cmd/exp/excess. Test-compiled OK (esp32:esp32:esp32).
- Default table: 0.6·cmd. This is deliberately high: no false trips, but a harder press is needed while DBW brakes hard.
  Measured so far: cmd ≤ 0.08 → shift ≤ 0.006 V.
- `brake_cal.py`: car in P, foot off, engaged, speed_pid stopped. It steps /dbw/brake 0 → 0.40 and prints measured shifts plus the C arrays to paste.
- Can run with the CURRENT firmware (its skip makes calibration safe). Then paste the table and flash with ignition OFF.

### Q31b — step-and-hold removed
The lock-out was e-Pedal related, not caused by the continuously changing throttle. `speed_pid.py` and `dbw_console.py` are restored from `.bak_step`: original smooth rate-limited PID, still 20 Hz, console heartbeat kept. Step-and-hold versions saved as `*.bak_stephold`; `astep`/`ahold` console commands are gone.
- speed_pid.py dt reverted 0.05 -> 0.03 s (~33 Hz, original); 20 Hz version saved as speed_pid.py.bak_20hz_on.
- p_gain reverted 0.01 -> 0.02 (original; i_gain 0.02 unchanged). Backups *.bak_kp01.
- Rise limit (accel_rate/accel_down_rate) and anti-windup removed: speed_pid.py = .bak_0650 (original 10-31 PID, kp 0.02 ki 0.02, dt 0.03). Console: arate removed, heartbeat + kp/ki kept. Backups *.bak_ratelimit.

## Q32 (2026-11-02) — original PID (no rise limit), e-Pedal OFF: failed
Bags: `05_49_57` and `05_51_45` (data). `05_46_03` has no engagement.
- Both runs: the throttle went 0 → 0.30 (cap) in ~1.5 s, at engage or right after PID braking. The car then accelerated ever more weakly and **plateaued at ~6.5–6.8 mph with 0.30 held for 10–20 s**. This is the same "always 7 mph" symptom as Q1.
- Compare Q31 (e-Pedal off, slow 0.03 steps): 0.15 → 7 mph quickly, 0.24 → 18 mph.
- After the brake-override disengage at 39.8 s (05_49_57), the driver's own pedal accelerated 5 → 14 mph at once, so the limit clears on disengage.
- bmax 4 was not in effect (PID brake reached 0.077–0.079).
- **Conclusion: a fast throttle rise IS a cause** (torque-limited plateau, latched until disengage), separate from the e-Pedal lock-out (Q30, decel). The rise limit from 10-31 is needed. Working combination so far: e-Pedal off + slow rise (Q31).
- 2026-11-02: brake-override mismatch firmware FLASHED (esp32-bluepad32:esp32:esp32; 921600 upload failed at 100%, 115200 succeeded, hash verified). Boots SAFE, relays off. Default table 0.6*cmd (not calibrated). Parked check pending.
- 2026-11-02: rise limit + anti-windup restored (speed_pid.py = .bak_ratelimit: kp 0.02, ki 0.02, dt 0.03, accel_rate 0.03/s, down 0.30/s); console arate back. No-limit version = *.bak_noratelimit.

## Q33 (2026-11-02) — `06_03_48`, new firmware, still no rise limit: same plateau
- Engaged 34.4 s, throttle 0 → 0.30 in ~1.5 s, speed plateaued at ~6.9 mph and drifted down to 6.3 mph with 0.30 held for 25 s. Same failure as Q32.
- Brake override worked on the new firmware: 3.232 vs base 3.358, cmd 0.00, so it tripped instantly. No false trips while engaged.
- Rise limit restored after this run (see line above).

## Q34 (2026-11-02) — `06_08_14`, smooth PID WITH rise limit (0.03/s), e-Pedal off: failed
- Engaged 19.1 s at 1 mph. Speed 1 → 4.2 mph by 23 s (throttle 0.10), then **stuck at 4.1–4.4 mph** while the throttle kept climbing to 0.30 (32 s). 5.9 mph at the disengage, 39 s.
- Q31 (worked, e-Pedal off) rose at the **same average rate**, 0.03 per 1 s, but as held steps; this run is a continuous 0.001-per-tick ramp.
- So with e-Pedal OFF:
  - held steps → work (3 re-rises)
  - smooth ramp → plateau
  - fast rise → plateau
- **Q31b was wrong**: continuously changing values DO matter. e-Pedal ON adds a further failure even with steps (Q30).
- Firmware writes ACCEL1/ACCEL2 as two separate MCP4728 single-channel writes (`dacPut` C then D, l.519–520). Every change briefly mismatches the two pedal channels: a candidate mechanism (APP plausibility counter), unproven.
- Recommendation: restore the Q31 configuration exactly (`*.bak_stephold`).
- 2026-11-02: restored Q31 working setup: speed_pid.py + dbw_console.py = *.bak_stephold (step-and-hold 0.03/1 s, dt 0.05, kp 0.01, rise 0.03/s). Smooth+rise-limit version = *.bak_smooth_rl.

## Q35 (2026-11-02) — `06_13_54`, Q31 setup restored (step-and-hold, 20 Hz, kp 0.01), e-Pedal off: WORKS
One engagement, 7.6–139.2 s, 8 target changes, no lock-out:

| target | result |
|---|---|
| 10 (from 1 mph) | 10.1–10.4 mph held |
| 15 | peak 17.2 (+2.2), settled ~15 |
| 20 | peak 23.1 (+3.1) |
| 10 / 12 | PID braked 0.056 max; dipped to 6.2 then back to 10.3–11.4 |
| 15 | peak 17.3 (+2.3) |
| 10 | dipped to 7.1, recovering |
| 20 | 7 → 22.8 mph at 0.27, override at 139.2 s |

- Brake override (new firmware): 3.166 vs base 3.356 (0.19 V), tripped instantly.
- Small glitch: at 129 s the throttle dipped 0.15 → 0.12 for ~1 s while u rose. This is a float floor issue in `step_hold` (0.15/0.03 → 4.999…), the same cause as the 0.24↔0.26 cap toggle. Harmless; a fix is to use round(x/step, 6) before floor.
- Confirms: e-Pedal OFF + step-and-hold = working configuration.
- 2026-11-02 22:xx: defaults changed: accel_rate 0.03 -> 0.06, p_gain 0.01 -> 0.02 (step-and-hold unchanged). Backups *.bak_ar03kp01.

### Recording (2026-11-03): GPS position added
`./record_bag.sh` (same env as road_test.sh). Topics: the previous list plus Xsens position:
- `/gnss` sensor_msgs/NavSatFix: raw GNSS receiver fix (lat, lon, alt, covariance, fix status)
- `/filter/positionlla` geometry_msgs/Vector3Stamped: fused GNSS/INS position, x = lat, y = lon, z = alt, 100 Hz
- `/gnss_pose` geometry_msgs/PoseStamped
Equivalent one-liner:
ros2 bag record /dbw/accel /dbw/brake /dbw/status /dbw/state /dbw/engaged /dbw/steering_deg /dbw/ads_brake_v /dbw/ads_steer_v /speed_pid/u /speed_pid/v_mph /filter/velocity /filter/positionlla /gnss /gnss_pose /rosout

## Route-based target speed (2026-11-03)
- `route_2026_11_03-13_40_36.csv`: manual 2-lap drive (DBW never engaged). 1302 points at ~10 Hz: t_s, lat, lon, speed_mph (max 21.5).
- `export_route_csv.py <bag> <out.csv>`: makes such a CSV from any bag with /filter/positionlla + /filter/velocity.
- `route_speed.py <csv>`: nearest route point to the live /filter/positionlla → publishes its speed on /speed_pid/target_mph, which speed_pid already subscribes to.
  - Forward-windowed search handles laps and overlaps.
  - Off route (> 10 m) → target 0.
  - Options: cap 20 mph, 0.5 mph quantum, --scale, --lookahead-s, --dry-run.
  - Tested by replaying the bag at 5×: the index advanced monotonically 0 → 1289 over both laps; targets matched the recording.
- road_test.sh: route_speed pane added right of speed_pid (typed, not run; newest route_*.csv, --scale 0.7 --lookahead-s 2; override with ROUTE_CSV / ROUTE_OPTS). Backup road_test.sh.bak_route.
