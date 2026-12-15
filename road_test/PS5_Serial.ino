// PS5_Serial.ino -- FabriceBoard_BP32_PID_v2 with the Bluepad32 / DualSense
// input REPLACED by a serial command link from a host PC (see car_serial.py).
// Everything downstream of the input (FF + PID steering, pedal DACs, relays,
// ADS driver override, CAN feedback, cal logging) is unchanged.
//
// SERIAL PROTOCOL (115200 8N1, one ASCII line per frame, '\n' terminated):
//   $C,<steerDeg>,<accel>,<brake>,<engage>*HH
//       steerDeg  steering angle target, deg, clamped to +-STEER_MAX_DEG (+ = same sign as CAN angle)
//       accel     0.0 .. 1.0
//       brake     0.0 .. 1.0
//       engage    1 = DBW requested (level, NOT a toggle), 0 = off
//       HH        2 hex digits: XOR of every char between '$' and '*' (NMEA style)
//   $R,<scale>*HH      set respScale (FF + KP trim, 0.3 .. 3.0) -- replaces D-pad Up/Down
//   d / x              (bare lines, only while disengaged) dump / erase /cal.csv
//
//   engage 1        -> replaces Square ; engage 0 -> replaces Circle
//   no valid $C frame for SERIAL_TIMEOUT_MS -> treated like a pad disconnect -> disengage
//   after ANY trip/override the host must send engage 0 then 1 again to re-engage
//   bad checksum / malformed frames are ignored (and counted in the status line)
//
// ---------------------------------------------------------------------------
// Original header follows (BP32 / gamepad specifics no longer apply):
//
// FabriceBoard_BP32_PID_v2.ino -- gamepad DBW with CLOSED-LOOP PID steering.
//
// 2026-09-22: this is an exact copy of the VALIDATED FabriceBoard_BP32_PID,
// with ONE change: CAL_LOG_ENABLED set to 1 (see that define below). The
// original stays untouched and validated. This exists so a stationary,
// supervised test can watch the relay stay engaged through what would
// otherwise be an automatic trip (CAN-feedback loss, |error|, runaway,
// non-convergence) -- the trip condition is still evaluated and logged to
// /cal.csv, it's just not ACTED on. It is NOT a "disable the safety trips"
// build -- do not drive on this variant, hands/feet off pedals only, per the
// CAL_LOG_ENABLED boot banner warning. Square/Circle still work normally.
// Port anything learned back to the real FabriceBoard_BP32_PID, don't treat
// this file itself as the thing to keep improving.
//
// Like FabriceBoard_BP32 (DualSense pairs straight to the ESP via Bluepad32,
// Square = engage, R2 = accel, L2 = brake), but the left stick commands a
// steering ANGLE. A FEED-FORWARD term maps the stick straight to a steering
// offset (immediate, proportional -- like the old open-loop BP32), and a PID
// loop on the CAN steering angle (ID 0x002) TRIMS it: kills steady-state
// error and hauls the wheel back to centre when the stick returns to 0.
// So it responds like the stick but still settles to a held position.
//
// D-pad Up/Down trims overall responsiveness (FF + KP) live, by feel.
//
// DRIVER OVERRIDE: the ADS1115 reads the real sensor-side pins (what the
// driver's own pedal / steering sensor is doing). Hit the brake or fight the
// wheel and it disengages back to manual. VERIFY the AIN->signal map on the
// car first with ADS_MONITOR 1 (see the block by ADS_AIN_BRAKE below).
//
//   left stick X  -> steering angle target  (+-STEER_MAX_DEG)
//   R2            -> accelerator  (open loop, direct)
//   L2            -> brake        (open loop, direct)
//   Square        -> engage (DEADMAN_LATCHING 1 = press to latch, press again off)
//   Circle        -> force disengage ;  pad disconnect -> disengage
//
// CLOSED LOOP NEEDS THE FRONT WHEELS ABLE TO MOVE (car rolling, or on stands).
// On a fully parked car the loop can't reduce the error and trips on
// non-convergence -- by design.
//
// POWER: run the ESP from the CAR only. Laptop USB on the car floats the
// ground and offsets every injected voltage -> false steering/brake lights.
// Flash with ignition OFF (CAN quiet), then unplug USB.
//
// BUILD: Bluepad32 core 4.0.4  ->  FQBN esp32-bluepad32:esp32:esp32
//   arduino-cli compile -b esp32-bluepad32:esp32:esp32 firmware/FabriceBoard_BP32_PID

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_MCP4728.h>
#include <mcp_can.h>
#include <math.h>
#include <LittleFS.h>   // used only if CAL_LOG_ENABLED (see config below); harmless otherwise
#include <esp_system.h> // esp_reset_reason() -- was the last boot a clean power-on or a reset?

// ============================ configuration ============================
#define FORCE_DBW         0          // 1 = relays engaged whenever the serial link is live (no engage flag)

// serial command link (replaces the gamepad)
#define SERIAL_BAUD        115200
#define SERIAL_TIMEOUT_MS  250       // no valid $C frame this long -> link dead -> disengage
#define SERIAL_LINE_MAX    64
#define TELEM_HZ           20        // compact $T telemetry frames to the host (0 = off)
#define BRAKE_OVERRIDES_ACCEL 1      // brake > 0.05 forces accel to 0

// steering command + loop
#define STEER_MAX_DEG     90.0f      // stick full deflection -> this angle target
#define SETPOINT_SLEW_DPT 6.0f       // max target change per control tick (deg); 6 @100Hz = 600 deg/s
#define FEEDBACK_SIGN    (+1)        // flip to -1 if the wheel runs away / error grows

// FEED-FORWARD: the stick maps DIRECTLY to a steering offset (like the old
// open-loop BP32), so the wheel responds immediately and proportionally. The
// PID then only TRIMS the residual -- pulls out steady-state error and hauls
// the wheel back to centre when the stick returns to 0. Best of both.
//   0 = pure PID (laggy: the integrator has to wind up to move the wheel).
#define FF_CNT_PER_DEG   3.0f        // counts of feed-forward per degree of target (90 deg -> 270 cnt ~= 0.27 V)

// PID gains -- now just a trim on top of the feed-forward, so lower KI.
// D-pad Up/Down scales FF + KP live (respScale) if DPAD_TRIM 1.
#define KP 1.6f
#define KI 0.6f
#define KD 0.4f
#define D_ALPHA        0.5f
#define I_CLAMP        250.0f
#define SHAKEOUT        0            // 1 = tiny output clamp for a first power-on
#define OUT_SAT_SHAKE  90.0f        //   ~0.09 V
#define OUT_SAT_FULL   420.0f       //   ~0.42 V total (FF + PID headroom)
#define OUT_SLEW_CNT   40.0f        // max steermag change per control tick

#define CTRL_HZ        100
#define FB_TIMEOUT_MS  400          // no CAN 0x002 while engaged -> disengage
// 2026-09-20: enabled after a real on-car brownout chain (4 resets, all
// POWERON not BROWNOUT -- see docs/HARDWARE.md "Known limits"). Root cause:
// holding the gamepad stick at full deflection commands sustained near-max
// feed-forward output REGARDLESS of measured angle (that's the point of
// feed-forward), which drives the real wheel into its mechanical hard stop
// and holds heavy EPS assist current there for as long as the stick is
// held -- FabriceBoard_PID_AutoSweep never hits this because its setpoint
// is bounded/self-returning and its output clamp is much smaller (OUT_SAT_CNT
// 250 vs this firmware's 420). This doesn't fix the supply margin (that's a
// hardware fix -- bulk cap at the ESP32's own 5V, see PCB_REDESIGN.md sec 2)
// but it stops feeding a multi-second stall that gives it time to sag.
// 2026-09-20: disabled again per user request (was disengaging steering
// after a few seconds on the ground, unrelated to the ADS override).
// !! This was the only thing standing between the board and the brownout
// chain above -- holding the stick against real resistance for several
// seconds has NO timeout protection now. The actual fix (bulk cap at the
// ESP32's own 5V rail, PCB_REDESIGN.md sec 2) still hasn't been done.
#define NONCONV_ENABLED  0
#define NONCONV_DEG    12.0f        // |error| stuck above this ...
// 3000, not the original 6000 -- the observed stall-to-reset window on car
// was ~5.4s, too close to 6s to guarantee this fires before the brownout.
#define NONCONV_MS     3000         //   ... this long without improving -> TRIP
#define RUNAWAY_TICKS  60           // saturated + |error| diverging this many ticks -> TRIP
#define ERR_ABS_TRIP   220.0f       // |error| over this (deg) -> TRIP
// 2026-09-22: v2-only -- all AUTOMATIC disengage triggers off (NONCONV_ENABLED
// above is already 0) EXCEPT the ADS driver-override, which is kept as a REAL,
// ACTIVE trip below (decoupled from CAL_LOG_ENABLED, which would otherwise
// suppress it too -- see ADS_OVERRIDE_ACTIVE). That's deliberate: the PID-
// health trips (CAN loss/|error|/runaway/nonconv) are what's being observed
// this run, but a driver's foot on the brake or hand on the wheel should
// still hand control back immediately regardless. Manual Square (toggle) /
// Circle (force off) are otherwise the only way this disengages -- that's
// the actual safety mechanism for this test, so stay hands-on. Purpose: watch full, uninterrupted
// PID behavior on a stationary/supervised run, then flip these back to 1 one
// at a time to see which trip actually needed to fire. Set all back to 1
// (matching the validated FabriceBoard_BP32_PID) before this leaves the bench.
#define TRIP_CAN_FEEDBACK_LOSS  0   // gates the FB_TIMEOUT_MS check below
#define TRIP_ERR_ABS            0   // gates the ERR_ABS_TRIP check below
#define TRIP_RUNAWAY            0   // gates the RUNAWAY_TICKS check below
#define ADS_OVERRIDE_ACTIVE     1   // real trip (not suppressed) -- overrides CAL_LOG_ENABLED for this one check only

#define DITHER_CNT     6            // differential steer dither, counts (~mV); 0 = off
#define DITHER_HZ      4.0f

#define CAN_STEER_ID   0x002
#define ANGLE_RAW_DIV  10.0f

// ---- driver override via the ADS1115 (reads the REAL sensor-side pins) ----
// The ADS is tapped on the "...S" pins, so even while engaged it sees what the
// driver's own pedal / steering sensor is doing. If the driver hits the brake
// or fights the wheel, disengage and hand control back.
//
// !! VERIFY THE CHANNEL MAP FIRST !!  Flash once with ADS_MONITOR 1, engine
// running + harness connected + NOT engaged, and watch the [ADS] line: press
// the brake pedal (see which AIN moves, note its rest V) and turn the wheel
// (see which AIN moves). Set ADS_AIN_BRAKE / ADS_AIN_STEER / *_SENSE_REST_V to
// match, then ADS_MONITOR 0.
#define ADS_MONITOR        0        // 1 = stream all 4 AINs, for mapping
#define ADS_OVERRIDE       1       // 1 = brake / steering override -> disengage
                                    //     turn ON only AFTER verifying the map (ADS_MONITOR 1)
// 2026-09-20: user confirms by hand on the physical hardware -- AIN0 = brake,
// AIN3 = steer, matching the values below. (A same-day ADS_MONITOR read had
// suggested the opposite; noted in git history but not treated as ground
// truth here -- physical confirmation wins.) Steering override behaves
// correctly on this map; the remaining complaint is BRAKE_OVR_DELTA needing
// too much pedal force, addressed below.
// 2026-09-20: swapped again based on live quick-sweep data, not just the
// earlier isolated press test -- across a whole session, "brakeAIN" (AIN0)
// swung 1.3-1.9V in lockstep with steering activity while "steerAIN" (AIN3)
// stayed flat within ~0.3V regardless of how hard the wheel was swept.
// Physical continuity (A0->relay8, A3->relay4) still matches the documented
// map; whatever real vehicle signal is actually live on those NC contacts
// does not match the relay labels.
// 2026-09-20: AIN1 test showed it reacts to our OWN commanded brake nearly
// as much as a real press (not isolated) -- back to AIN3 for brake per
// user's read of the hardware. AIN3 has a known, characterized self-effect
// from brake commands too (the original brake->steer cross-talk finding),
// so the brakeCmdActive gate above (skip the check while we're actively
// commanding brake ourselves) is what actually makes this workable, not
// the channel choice alone.
// 2026-10-28: back to the PHYSICAL map (AIN0 = brake, AIN3 = steer). The swaps
// above were driven by a reader bug: adsService() read the result 10 ms after
// starting a conversion, which on this ADS was usually BEFORE it finished, so
// each slot got the PREVIOUS channel's value (2-channel mode = swapped). Now
// verified via the config register (OS + MUX). Confirmed on the car, ignition
// on, disengaged: brake pedal moved AIN0 3.43 -> ~2.75 V with AIN3 flat; wheel
// moved AIN3 2.46 -> 2.28 / 2.79 V with AIN0 flat.
#define ADS_AIN_BRAKE      0
#define ADS_AIN_STEER      3
// The override SELF-CALIBRATES: it snapshots both AINs right after you engage
// and triggers on the CHANGE from that baseline, so it doesn't need the rest
// voltages to be known. (Assumes you're not already braking / hard-turning at
// the instant you engage.)
// 0.25 needed noticeably more foot force than felt right once steering was
// fixed. Brake's own self-effect from OUR commanded brake measured ~0.06V
// (see git history), and the on-car calibration's steady 0% noise floor sat
// ~0.06-0.08V -- 0.15 stays a comfortable ~2x above that floor while being
// meaningfully more sensitive to a real press than 0.25 was. Retune further
// from here if it's still not sensitive enough, or if it starts false-
// tripping on noise (watch [ads-dbg] brake d/threshold to see the margin).
// 2026-09-20: 0.15 still needed significant pedal force -- tightened to 0.10.
// Still ~1.3x the ~0.06-0.08V documented noise floor, so some margin remains,
// but less than before. Watch [ads-dbg] brake d/threshold; if this starts
// false-tripping on noise/vibration alone (no one touching the pedal), back
// it off toward 0.12-0.15 rather than going lower.
#define BRAKE_OVR_DELTA    0.10f    // |brake AIN - its value at engage| over this -> brake pressed
// 2026-11-02: brake override while DBW itself brakes ("mismatch" check).
// Before: the brake check was SKIPPED whenever cmdBrake > 0.05, so a driver
// press during PID braking (e-Pedal off -> PID brakes on every slow-down)
// was ignored. Now: our own commanded brake pulls the sensor-side AIN by an
// EXPECTED amount (table below); only the press BEYOND that expectation
// counts. Trip when (baseline - AIN) - expected(cmdBrake) > BRAKE_OVR_DELTA.
// Table: measured 2026-11-02 bags: cmd <= 0.08 -> shift <= 0.006 V;
// 2026-09-20 note: cmd 1.0 -> ~0.5-0.6 V. In between NOT YET MEASURED, so
// the defaults are a deliberately HIGH (= less sensitive, no false trips)
// straight line 0.6*cmd. Run brake_cal.py (car in P, foot off) and replace
// with measured values + ~0.03 V margin to make it more sensitive.
static const float BRAKE_EXP_CMD[]   = {0.00f, 0.10f, 0.20f, 0.30f, 0.50f, 1.00f};
static const float BRAKE_EXP_SHIFT[] = {0.00f, 0.06f, 0.12f, 0.18f, 0.30f, 0.60f};
#define BRAKE_EXP_HOLD_MS  400      // expected shift = peak over this window, so the sensor lagging a
                                    // brake RELEASE isn't mistaken for a foot press
// 2026-09-20: disabled pending further investigation (see git history --
// AIN0 self-effect during active steering can reach ~1.3-1.9V, bigger than
// anything tuned for so far; brake's fix doesn't port directly since
// steering has no clean "off" state to gate on). Brake override, and all
// non-ADS trips (feedback loss, |error| sanity, runaway, non-convergence)
// are unaffected by this and stay active.
#define STEER_OVR_ENABLED  0 
// 0.75V matches CAPSTONECONTROLLER.ino's proven-on-the-real-car steering
// threshold (~/Downloads/CAPSTONECONTROLLER) -- nearly double our original
// 0.40V guess. That project didn't bother compensating the steer sensor for
// its own commanded output either (no formula, just a wide margin + a
// settle gate on the steering check only) -- same strategy adopted below:
// drop the fragile 2-point linear cross-talk model (see git history,
// STEER_BRAKE_COUPLE_V) in favor of a flat margin wide enough to clear the
// measured ~0.465V brake->steer coupling with real headroom, since it turned
// out not to be linear anyway and never covered the post-release recovery
// tail. Known tradeoff (also true on the proven legacy board, per user):
// real human steering override now needs more force, and is asymmetric
// left vs right -- that asymmetry pre-dates this project (same symptom on
// CAPSTONECONTROLLER, same single-ended tap of what's presumably a
// differential torque sensor) -- not something introduced here.
// 2026-09-20: 0.75V (the CAPSTONECONTROLLER-matched value above) still
// tripped on a normal gamepad steer during on-car testing. No fresh
// [ads-dbg] peak-delta reading was captured before this change -- this is a
// speculative widen to unblock a test, NOT a measured retune. Watch the
// steer line ("d %.3f/%.2f") on the next test: if it still trips, that
// printed delta at the moment of the trip IS the number to set this to
// (with margin), replacing the guess below.
#define STEER_OVR_DELTA    1.20f    // |steer AIN change from baseline| over this -> fighting
#define OVR_GRACE_MS       500      // ignore overrides / take the baseline this long after engaging
#define OVR_BASE_SAMPLES   8        // baseline = mean of this many verified samples per channel (~160 ms)
// Separate counters, CAPSTONECONTROLLER.ino-style (its tripcount/stripcount
// were genuinely independent variables, tuned separately) -- not shared like
// the old single ovrCount. Steering gets a much longer requirement: with no
// rollers, the PID fights real tire/ground friction, which can draw a bigger
// and less predictable current spike than the calibration sweep's gentle
// held-position test ever produced -- but that's a brief spike that decays,
// while a real human fighting the wheel stays elevated for as long as they
// do it. Requiring steering to stay over threshold for longer filters the
// spike without weakening detection of a sustained real grab.
#define BRAKE_OVR_CONSEC   3        // brake: require this many consecutive ticks (~30ms @ 100Hz)
#define STEER_OVR_CONSEC   35       // steer: require this many consecutive ticks (~350ms @ 100Hz) --
                                    // widened from 20 (~200ms) alongside STEER_OVR_DELTA above, same
                                    // "speculative, not measured" caveat applies
#define OVR_SETTLE_MS      400      // ignore override math for this long after OUR OWN command
                                    // changes -- switching transients overshoot past the eventual
                                    // steady value right at a command change. CAPSTONECONTROLLER.ino
                                    // used the same idea (200ms gate on its steering check only).

// prints live brake/steer AIN + baseline + delta-vs-threshold @ 5Hz while
// engaged, so you can SEE why it isn't tripping instead of guessing.
#define ADS_DEBUG          1

// ---- ONE-TIME CALIBRATION LOGGING -- set to 0 once you're done calibrating ----
// Logs command vs. real sensor reading to internal flash while engaged (no
// laptop needed -- car-powered only), so we can fit a real ADS_OVR
// compensation instead of the guessed VFS/4096 conversion. While this is 1,
// the ADS override TRIP IS SUPPRESSED (still computed + logged/printed, just
// doesn't disengage) so a sweep isn't cut short by the very miscalibration
// we're trying to fix. !! DO NOT DRIVE WITH THIS SET TO 1 !! It exists only
// for a deliberate, hands-and-feet-off, engine-idling/parked calibration
// sweep. Flip back to 0 and reflash before any real use.
#define CAL_LOG_ENABLED    1
#define CAL_LOG_PERIOD_MS  100

#define ADS_SDA 14
#define ADS_SCL 27
#define ADS_ADDR 0x48

// ============================ pin map ============================
#define DAC1_SDA 21
#define DAC1_SCL 22
#define DAC2_SDA 33
#define DAC2_SCL 32
#define CAN_CS    5
#define MODE_SRC 12
#define MODE_SNS 13
static const uint8_t RELAY_PINS[3] = { 15, 4, 0 };
#define MCP4728_ADDR 0x60

// ============================ Leaf calibration (volts) ============================
static const float ACCEL1_0 = 0.37f, ACCEL1_100 = 2.32f;
static const float ACCEL2_0 = 0.75f, ACCEL2_100 = 4.32f;
// 2026-12-03: full-press end moved 1.48 -> 1.77 V (brake1). Measured on the car (READY, Park,
// disengaged, brake_full_cal.py): brake1 sensor rest 3.426 V, three full presses 1.766/1.765/
// 1.769 V -- the old 1.48 V was beyond what the real pedal can produce. brake2 (not wired to
// the ADS, never measured) is kept the mirror image so b1 + b2 = 4.86 V at every command, the
// same relationship as before. Effect: the same cmdBrake now outputs ~15% less voltage swing
// (span 1.61 V instead of 1.90 V); e.g. bmax 30% -> 2.90 V (was 2.81 V).
// Old values: BRAKE1_100 = 1.48f, BRAKE2_100 = 3.38f.
static const float BRAKE1_0 = 3.38f, BRAKE1_100 = 1.77f;
static const float BRAKE2_0 = 1.48f, BRAKE2_100 = 3.09f;
static const float STEER_CENTER = 2.47f;
static const float VFS = 4.096f;

// ============================ globals ============================
Adafruit_MCP4728 dac1, dac2;
TwoWire I2C_DAC1(0), I2C_DAC2(1);
MCP_CAN CAN0(CAN_CS);
bool dac1_ok = false, dac2_ok = false, can_ok = false;

// latest command from the host (written by serialService, read by loop)
float serSteerDeg = 0, serAccel = 0, serBrake = 0;
bool  serEngage = false;
uint32_t lastSerMs = 0;                // millis() of last valid $C frame (0 = never)
uint32_t serFrames = 0, serBad = 0;

float satNow = SHAKEOUT ? OUT_SAT_SHAKE : OUT_SAT_FULL;
float respScale = 1.0f;              // live D-pad trim on FF + KP  (0.3 .. 3.0)

float cmdAccel = 0, cmdBrake = 0, cmdStick = 0;
bool  deadman = false, trip = false;

int16_t angleRaw = 0;
float   angleDeg = 0;
uint32_t lastAngleMs = 0, angleFrames = 0;

float targetDeg = 0, targetSlewed = 0;
float lastError = 0, integral = 0, derivative = 0, lastOut = 0;
float prevAbsErr = 0; int runawayCount = 0;
uint32_t nonconvStartMs = 0; float nonconvBestErr = 1e9;
bool relaysEngaged = false;
uint32_t engagedAtMs = 0;

bool ads_ok = false;
float adsV[4] = { 0, 0, 0, 0 };
uint8_t adsSeqIdx = 0;
uint32_t adsConvStartMs = 0;
int bOvrCount = 0, sOvrCount = 0;

uint32_t lastCtrlUs = 0;
const uint32_t CTRL_PERIOD_US = 1000000UL / CTRL_HZ;
uint32_t lastPrintMs = 0;

#if CAL_LOG_ENABLED
#define CAL_LOG_PATH "/cal.csv"
#define CAL_LOG_MAX_BYTES (256UL * 1024UL)   // stop appending past this (~20 min engaged @ 10 Hz)
#define CAL_LOG_HEADER "ms,cmdAccel,cmdBrake,targetDeg,lastOut,angleDeg,brakeAIN,steerAIN"
File calLogFile;
uint32_t lastCalLogMs = 0, lastCalFlushMs = 0;
size_t calSize = 0;

static size_t calFileSize() {
  File f = LittleFS.open(CAL_LOG_PATH, "r");
  size_t n = f ? f.size() : 0;
  if (f) f.close();
  return n;
}
// (re)open for append, writing the header into a fresh file; stays closed if full
static void calOpenForAppend() {
  if (calSize >= CAL_LOG_MAX_BYTES) return;
  bool freshFile = calSize == 0;
  calLogFile = LittleFS.open(CAL_LOG_PATH, "a");
  if (calLogFile && freshFile) calLogFile.println(CAL_LOG_HEADER);
}
// serial commands, only honoured while disengaged (dumping blocks loop()):
//   d = dump /cal.csv    x = erase /cal.csv
// (the char now arrives via serialService()'s line parser -> calPendingCmd)
char calPendingCmd = 0;
static void calSerialCommands(bool engaged) {
  char c = calPendingCmd;
  calPendingCmd = 0;
  if (c != 'd' && c != 'x') return;
  if (engaged) { Serial.println(F("  [cal] send engage 0 before dump/erase")); return; }
  if (calLogFile) calLogFile.close();
  if (c == 'd') {
    File f = LittleFS.open(CAL_LOG_PATH, "r");
    Serial.println(F("\n===== CAL LOG DUMP (/cal.csv) ====="));
    if (f) { uint8_t buf[256]; while (f.available()) Serial.write(buf, f.read(buf, sizeof buf)); f.close(); }
    Serial.println(F("===== END CAL LOG DUMP ====="));
  } else {
    LittleFS.remove(CAL_LOG_PATH);
    Serial.println(F("  [cal] /cal.csv erased"));
  }
  calSize = calFileSize();
  calOpenForAppend();
}
#endif

// ================= software I2C ADS1115 (GPIO14/27), non-blocking =================
#define SWDLY() delayMicroseconds(5)
static inline void sda_hi() { pinMode(ADS_SDA, INPUT_PULLUP); }
static inline void sda_lo() { pinMode(ADS_SDA, OUTPUT); digitalWrite(ADS_SDA, LOW); }
static inline void scl_hi() { pinMode(ADS_SCL, INPUT_PULLUP); }
static inline void scl_lo() { pinMode(ADS_SCL, OUTPUT); digitalWrite(ADS_SCL, LOW); }
static inline int  sda_rd() { pinMode(ADS_SDA, INPUT_PULLUP); return digitalRead(ADS_SDA); }
static void sw_start() { sda_hi(); scl_hi(); SWDLY(); sda_lo(); SWDLY(); scl_lo(); SWDLY(); }
static void sw_stop()  { sda_lo(); SWDLY(); scl_hi(); SWDLY(); sda_hi(); SWDLY(); }
static bool sw_wr(uint8_t b) {
  for (int i = 0; i < 8; i++) { (b & 0x80) ? sda_hi() : sda_lo(); b <<= 1;
    SWDLY(); scl_hi(); SWDLY(); scl_lo(); SWDLY(); }
  sda_hi(); SWDLY(); scl_hi(); SWDLY(); int ack = sda_rd(); scl_lo(); SWDLY();
  return ack == 0;
}
static uint8_t sw_rd(bool ack) {
  uint8_t b = 0; sda_hi();
  for (int i = 0; i < 8; i++) { b <<= 1; SWDLY(); scl_hi(); SWDLY();
    if (sda_rd()) b |= 1; scl_lo(); SWDLY(); }
  ack ? sda_lo() : sda_hi(); SWDLY(); scl_hi(); SWDLY(); scl_lo(); SWDLY(); sda_hi();
  return b;
}
static bool adsPing() { sw_start(); bool ok = sw_wr((ADS_ADDR << 1) | 0); sw_stop(); return ok; }
// 2026-10-28: write/read now report whether every byte was ACKed. On the car,
// right after the relays switch, conversions were silently lost and the
// previous channel's result got stored in the other channel's slot (brake and
// steer reading the identical value), which corrupted the override baseline.
static bool adsWriteReg(uint8_t reg, uint16_t val) {
  sw_start();
  bool ok = sw_wr((ADS_ADDR << 1) | 0) && sw_wr(reg) && sw_wr(val >> 8) && sw_wr(val & 0xFF);
  sw_stop();
  return ok;
}
static uint16_t adsReadReg(uint8_t reg, bool *ok) {
  sw_start(); bool a = sw_wr((ADS_ADDR << 1) | 0) && sw_wr(reg);
  sw_start(); a = a && sw_wr((ADS_ADDR << 1) | 1);
  uint8_t hi = sw_rd(true), lo = sw_rd(false); sw_stop();
  if (ok) *ok = a;
  return ((uint16_t)hi << 8) | lo;
}
static const uint8_t ADS_MUX[4] = { 0x4, 0x5, 0x6, 0x7 };
// start a single-shot conversion on AINx (PGA +-6.144V, 128 SPS) -- returns immediately
static bool adsStartConv(uint8_t ch) {
  uint16_t cfg = 0x8000 | (ADS_MUX[ch & 3] << 12) | (0x0 << 9) | (0x1 << 8) | (0x4 << 5) | 0x03;
  return adsWriteReg(0x01, cfg);
}

#if ADS_MONITOR
static const uint8_t adsSeq[] = { 0, 1, 2, 3 };
#else
static const uint8_t adsSeq[] = { ADS_AIN_BRAKE, ADS_AIN_STEER };
#endif
#define ADS_SEQ_N ((int)(sizeof(adsSeq) / sizeof(adsSeq[0])))

uint32_t adsFresh[4] = { 0, 0, 0, 0 };  // count of VERIFIED samples stored per AIN
uint32_t adsBad = 0;                     // conversions discarded (NACK / not done / wrong mux)

// call every control tick: advances one non-blocking ADS conversion.
// A result is stored only if the config register confirms the conversion is
// finished (OS=1) AND was on the channel we asked for; otherwise it's dropped
// and the same channel is converted again.
static void adsService(uint32_t nowMs) {
  if (!ads_ok) return;
  uint8_t ch = adsSeq[adsSeqIdx];
  if (adsConvStartMs == 0) { adsStartConv(ch); adsConvStartMs = nowMs; return; }
  if (nowMs - adsConvStartMs < 10) return;                 // conversion not done yet
  bool okCfg, okVal;
  uint16_t cfg = adsReadReg(0x01, &okCfg);
  bool done  = okCfg && (cfg & 0x8000);
  bool rightMux = okCfg && (((cfg >> 12) & 0x7) == ADS_MUX[ch & 3]);
  if (okCfg && !(cfg & 0x8000) && rightMux && nowMs - adsConvStartMs < 40) return;   // still converting
  if (done && rightMux) {
    int16_t raw = (int16_t)adsReadReg(0x00, &okVal);
    if (okVal) {
      adsV[ch & 3] = raw * 0.0001875f;
      adsFresh[ch & 3]++;
      adsSeqIdx = (adsSeqIdx + 1) % ADS_SEQ_N;
    } else adsBad++;
  } else adsBad++;
  adsStartConv(adsSeq[adsSeqIdx]);                         // next channel, or retry this one
  adsConvStartMs = nowMs;
}

// ============================ DAC ============================
static void dacPut(Adafruit_MCP4728 &d, MCP4728_channel_t ch, float v) {
  if (v < 0) v = 0;
  long c = lroundf(v / VFS * 4096.0f);
  if (c > 4095) c = 4095;
  d.setChannelValue(ch, (uint16_t)c, MCP4728_VREF_INTERNAL, MCP4728_GAIN_2X);
}
static float lrp(float a, float b, float t) { return a + (b - a) * t; }
// expected sensor-side brake AIN shift caused by OUR OWN cmdBrake (piecewise-linear table)
static float brakeExpShift(float c) {
  const int n = sizeof(BRAKE_EXP_CMD) / sizeof(BRAKE_EXP_CMD[0]);
  if (c <= BRAKE_EXP_CMD[0]) return BRAKE_EXP_SHIFT[0];
  for (int i = 1; i < n; i++)
    if (c <= BRAKE_EXP_CMD[i])
      return lrp(BRAKE_EXP_SHIFT[i-1], BRAKE_EXP_SHIFT[i], (c - BRAKE_EXP_CMD[i-1]) / (BRAKE_EXP_CMD[i] - BRAKE_EXP_CMD[i-1]));
  return BRAKE_EXP_SHIFT[n-1];
}

// DAC1 A/B/C/D -> relay 8/7/6/5 = brake1/brake2/accel1/accel2
// DAC2 A/B     -> relay 4/3     = steer1/steer2
static void sendVolt(float s1, float s2, float a1, float a2, float b1, float b2) {
  if (DITHER_CNT > 0) {
    float w = DITHER_CNT * (VFS / 4096.0f) *
              sinf(2.0f * (float)M_PI * DITHER_HZ * millis() * 1e-3f);
    s1 += w; s2 -= w;
  }
  if (dac1_ok) {
    dacPut(dac1, MCP4728_CHANNEL_A, b1);
    dacPut(dac1, MCP4728_CHANNEL_B, b2);
    dacPut(dac1, MCP4728_CHANNEL_C, a1);
    dacPut(dac1, MCP4728_CHANNEL_D, a2);
  }
  if (dac2_ok) {
    dacPut(dac2, MCP4728_CHANNEL_A, s1);
    dacPut(dac2, MCP4728_CHANNEL_B, s2);
  }
}

static void outputRest() { sendVolt(STEER_CENTER, STEER_CENTER, ACCEL1_0, ACCEL2_0, BRAKE1_0, BRAKE2_0); }

static void setRelays(bool en) {
  uint8_t lvl = en ? LOW : HIGH;
  for (uint8_t p : RELAY_PINS) digitalWrite(p, lvl);
  relaysEngaged = en;
}

// ============================ CAN ============================
static void pollCan() {
  if (!can_ok) return;
  unsigned long id; uint8_t len, b[8];
  while (CAN0.checkReceive() == CAN_MSGAVAIL) {
    if (CAN0.readMsgBuf(&id, &len, b) != CAN_OK) break;
    if (id == CAN_STEER_ID && len >= 2) {
      angleRaw = (int16_t)(b[0] | (b[1] << 8));
      angleDeg = ((float)angleRaw / ANGLE_RAW_DIV) * FEEDBACK_SIGN;
      lastAngleMs = millis();
      angleFrames++;
    }
  }
}

// ============================ PID ============================
static void pidReset() {
  lastError = integral = derivative = lastOut = 0;
  prevAbsErr = 0; runawayCount = 0;
  nonconvStartMs = 0; nonconvBestErr = 1e9;
}
// PID TRIM only (P+I+D), clamped to +-sat. No slew here -- the loop slews the
// FF + trim total. kp is passed so the D-pad live scale can apply.
static float pidStep(float target, float meas, float dt, float kp, float sat) {
  if (dt <= 0) dt = 1.0f / CTRL_HZ;
  if (dt > 0.2f) dt = 0.2f;
  float err = target - meas;
  float dRaw = (err - lastError) / dt;
  derivative = D_ALPHA * derivative + (1.0f - D_ALPHA) * dRaw;
  float uPre = kp * err + KI * integral + KD * derivative;
  bool sat_c = (uPre > sat && err > 0) || (uPre < -sat && err < 0);
  if (!sat_c) integral += err * dt;
  if (integral >  I_CLAMP) integral =  I_CLAMP;
  if (integral < -I_CLAMP) integral = -I_CLAMP;
  float u = kp * err + KI * integral + KD * derivative;
  lastError = err;
  if (u >  sat) u =  sat;
  if (u < -sat) u = -sat;
  return u;   // counts
}

// ============================ serial command link ============================
// Parses "$C,steer,accel,brake,engage*HH" / "$R,scale*HH" / "d" / "x" lines.
static char serBuf[SERIAL_LINE_MAX];
static uint8_t serLen = 0;
static bool serOverflow = false;

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

static void serialHandleLine(char *line, uint32_t nowMs) {
  if ((line[0] == 'd' || line[0] == 'x') && line[1] == 0) {
#if CAL_LOG_ENABLED
    calPendingCmd = line[0];
#endif
    return;
  }
  if (line[0] != '$') { serBad++; return; }
  char *star = strchr(line, '*');
  if (!star || hexVal(star[1]) < 0 || hexVal(star[2]) < 0 || star[3] != 0) { serBad++; return; }
  uint8_t sum = 0;
  for (char *p = line + 1; p < star; p++) sum ^= (uint8_t)*p;
  if (sum != (uint8_t)((hexVal(star[1]) << 4) | hexVal(star[2]))) { serBad++; return; }
  *star = 0;

  if (line[1] == 'C' && line[2] == ',') {
    float s, a, b; int e;
    if (sscanf(line + 3, "%f,%f,%f,%d", &s, &a, &b, &e) != 4 || isnan(s) || isnan(a) || isnan(b)) { serBad++; return; }
    serSteerDeg = constrain(s, -STEER_MAX_DEG, STEER_MAX_DEG);
    serAccel = constrain(a, 0.0f, 1.0f);
    serBrake = constrain(b, 0.0f, 1.0f);
    serEngage = (e == 1);
    lastSerMs = nowMs ? nowMs : 1;
    serFrames++;
  } else if (line[1] == 'R' && line[2] == ',') {
    float r;
    if (sscanf(line + 3, "%f", &r) != 1 || isnan(r)) { serBad++; return; }
    respScale = constrain(r, 0.3f, 3.0f);
    Serial.printf("  respScale %.2f\n", respScale);
  } else {
    serBad++;
  }
}

// drain the UART without blocking; call every loop() pass
static void serialService() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!serOverflow && serLen > 0) { serBuf[serLen] = 0; serialHandleLine(serBuf, millis()); }
      else if (serOverflow) serBad++;
      serLen = 0; serOverflow = false;
    } else if (serLen < SERIAL_LINE_MAX - 1) {
      serBuf[serLen++] = c;
    } else {
      serOverflow = true;
    }
  }
}

// ============================ setup ============================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  for (uint8_t p : RELAY_PINS) { pinMode(p, OUTPUT); digitalWrite(p, HIGH); }
  pinMode(MODE_SRC, OUTPUT); digitalWrite(MODE_SRC, HIGH);
  pinMode(MODE_SNS, INPUT_PULLDOWN);

  I2C_DAC1.begin(DAC1_SDA, DAC1_SCL, 400000);
  I2C_DAC2.begin(DAC2_SDA, DAC2_SCL, 400000);
  dac1_ok = dac1.begin(MCP4728_ADDR, &I2C_DAC1);
  dac2_ok = dac2.begin(MCP4728_ADDR, &I2C_DAC2);

  sda_hi(); scl_hi();
  ads_ok = adsPing();

  SPI.begin(18, 19, 23, CAN_CS);
  can_ok = (CAN0.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) == CAN_OK);
  if (can_ok) CAN0.setMode(MCP_NORMAL);

  outputRest();
  lastCtrlUs = micros();
  lastAngleMs = millis();

  Serial.println(F("\n===== FabriceBoard DBW  (SERIAL host link + feed-forward + PID steering) ====="));
  Serial.printf("  DAC1:%s DAC2:%s CAN:%s ADS:%s   STEER_MAX=%.0f  clamp=%.0f cnt  FF=%.1f cnt/deg  KP %.2f KI %.2f KD %.2f  FB_SIGN %+d\n",
                dac1_ok ? "ok" : "MISSING", dac2_ok ? "ok" : "MISSING", can_ok ? "ok" : "MISSING",
                ads_ok ? "ok" : "MISSING",
                STEER_MAX_DEG, satNow, FF_CNT_PER_DEG, KP, KI, KD, FEEDBACK_SIGN);
  Serial.printf("  driver override: %s (brake AIN%d +-%.2fV, steer AIN%d div %.2fV, self-baselined)%s\n",
                ADS_OVERRIDE ? "ON" : "off", ADS_AIN_BRAKE, BRAKE_OVR_DELTA,
                ADS_AIN_STEER, STEER_OVR_DELTA, ADS_MONITOR ? "  [ADS_MONITOR]" : "");
  Serial.printf("  host frames: $C,steerDeg,accel,brake,engage*HH  (timeout %d ms)   $R,respScale*HH\n", SERIAL_TIMEOUT_MS);
  Serial.println(F("  Front wheels must be free, or it trips."));

#if CAL_LOG_ENABLED
  Serial.println(F("\n  !!!! v2 DIAGNOSTIC BUILD -- CAN-feedback-loss / |error| / runaway /   !!!!"));
  Serial.println(F("  !!!! non-convergence trips are OFF. ADS driver-override is ACTIVE (real  !!!!"));
  Serial.println(F("  !!!! trip, not suppressed) -- pedal/wheel input still hands back control. !!!!"));
  Serial.println(F("  !!!! host engage=0 / link loss are otherwise the ONLY disengage. Stat.,  !!!!"));
  Serial.println(F("  !!!! supervised, hands-on only -- this is not a driving build.            !!!!"));
  const char *bootResetReason;
  {
    esp_reset_reason_t rr = esp_reset_reason();
    bootResetReason = rr == ESP_RST_POWERON  ? "POWERON (clean)" :
                      rr == ESP_RST_SW       ? "SW (reflash/soft reset)" :
                      rr == ESP_RST_PANIC    ? "PANIC (crash!)" :
                      rr == ESP_RST_INT_WDT  ? "INT_WDT" :
                      rr == ESP_RST_TASK_WDT ? "TASK_WDT (loop hung!)" :
                      rr == ESP_RST_WDT      ? "WDT" :
                      rr == ESP_RST_BROWNOUT ? "BROWNOUT (power sagged!)" :
                      rr == ESP_RST_EXT      ? "EXT (reset pin/button)" : "other";
    Serial.printf("  [cal] reset reason: %s\n", bootResetReason);
  }
  if (LittleFS.begin(true)) {
    // 2026-10-14: NO automatic dump here any more. setup() used to stream the
    // whole /cal.csv to serial before loop() ever ran; at 115200 baud a 265 s
    // log took ~124 s, and the gamepad's Square was ignored that whole time
    // (relay never engaged -- "fixed" only by swapping to an ESP32 with an
    // empty flash). Dump on demand instead: send 'd' over serial while
    // disengaged ('x' erases). See calSerialCommands().
    calSize = calFileSize();
    Serial.printf("  [cal] /cal.csv holds %u bytes (cap %u) -- serial 'd' = dump, 'x' = erase (while disengaged)\n",
                  (unsigned)calSize, (unsigned)CAL_LOG_MAX_BYTES);
    // APPEND, never truncate automatically -- an unseen mid-test reset must
    // not silently erase data nobody was watching serial to catch. Data
    // accumulates across power cycles until CAL_LOG_MAX_BYTES, then logging
    // stops (data kept) until you dump + erase it.
    calOpenForAppend();
    if (calLogFile) {
      // Marker row for THIS boot, written as a comment line so it survives in
      // the CSV without breaking column parsing (skip lines starting with #).
      // This is what tells you WHY a mid-test reset happened next time you
      // dump the log, instead of just that millis() jumped backward.
      calLogFile.printf("# boot reset_reason=%s\n", bootResetReason);
      calLogFile.flush();
      Serial.println(F("  [cal] logging armed -> /cal.csv (APPEND mode -- survives a mid-test reset)"));
    } else if (calSize >= CAL_LOG_MAX_BYTES) {
      Serial.println(F("  [cal] /cal.csv FULL -- logging paused. send 'd' to dump, then 'x' to erase"));
    } else {
      Serial.println(F("  [cal] could not open /cal.csv for writing"));
    }
  } else {
    Serial.println(F("  [cal] LittleFS mount FAILED -- no calibration logging this session"));
  }
#endif
}

// ============================ loop ============================
void loop() {
  serialService();
  pollCan();
  digitalWrite(MODE_SRC, HIGH);

  uint32_t nowUs = micros();
  if (nowUs - lastCtrlUs < CTRL_PERIOD_US) { vTaskDelay(1); return; }
  float dt = (nowUs - lastCtrlUs) * 1e-6f;
  lastCtrlUs = nowUs;
  uint32_t nowMs = millis();

  adsService(nowMs);                            // advance one non-blocking ADS conversion

  // ---- read the host serial link (replaces the pad) ----
  bool padLive = lastSerMs != 0 && (nowMs - lastSerMs) <= SERIAL_TIMEOUT_MS;
  static bool prevPadLive = false;
  if (padLive != prevPadLive) {
    Serial.println(padLive ? F("  [host] link up") : F("  [host] link LOST -> disengage"));
    prevPadLive = padLive;
  }
  if (padLive) {
    cmdStick = serSteerDeg / STEER_MAX_DEG;     // degrees -> the old -1..1 stick scale
    cmdAccel = serAccel;
    cmdBrake = serBrake;
#if BRAKE_OVERRIDES_ACCEL
    if (cmdBrake > 0.05f) cmdAccel = 0;
#endif
  } else {
    cmdStick = cmdAccel = cmdBrake = 0;
  }

  // ---- deadman: host engage flag (level), dropped on link loss ----
  deadman = padLive && serEngage;
  if (trip && !deadman) trip = false;          // re-arm after disengage clears a trip

#if FORCE_DBW
  bool engaged = padLive && !trip;
#else
  bool engaged = deadman && !trip;
#endif

  // ---- driver override via the ADS (real sensor-side pins) ----
  static bool wasEngaged = false, ovrBaselined = false;
  static float bBaseline = 0, sBaseline = 0;
  static float prevCmdBrake = 0, prevTargetSlewed = 0;
  static uint32_t settleUntilMs = 0;
  if (engaged && !wasEngaged) { engagedAtMs = nowMs; bOvrCount = 0; sOvrCount = 0; ovrBaselined = false; }
  wasEngaged = engaged;
  // any change to OUR OWN command starts a short settle window -- switching
  // transients (relay/DAC current step) overshoot past the eventual steady
  // value right at the instant of change, which a brief gamepad tap never
  // gets past, so steady-state compensation alone can't catch it
  if (fabsf(cmdBrake - prevCmdBrake) > 0.02f || fabsf(targetSlewed - prevTargetSlewed) > 1.0f) {
    settleUntilMs = nowMs + OVR_SETTLE_MS;
  }
  prevCmdBrake = cmdBrake; prevTargetSlewed = targetSlewed;
#if ADS_OVERRIDE
  // baseline = mean of OVR_BASE_SAMPLES fresh, verified samples per channel,
  // collected right after the grace window (was a single snapshot, which a
  // lost conversion could corrupt). No trip checks until it's complete.
  static float bSum = 0, sSum = 0;
  static int bN = 0, sN = 0;
  static uint32_t bSeen = 0, sSeen = 0;
  if (!engaged) { bSum = sSum = 0; bN = sN = 0; bSeen = adsFresh[ADS_AIN_BRAKE & 3]; sSeen = adsFresh[ADS_AIN_STEER & 3]; }
  if (engaged && ads_ok && !ovrBaselined && (nowMs - engagedAtMs > OVR_GRACE_MS)) {
    if (adsFresh[ADS_AIN_BRAKE & 3] != bSeen && bN < OVR_BASE_SAMPLES) { bSeen = adsFresh[ADS_AIN_BRAKE & 3]; bSum += adsV[ADS_AIN_BRAKE & 3]; bN++; }
    if (adsFresh[ADS_AIN_STEER & 3] != sSeen && sN < OVR_BASE_SAMPLES) { sSeen = adsFresh[ADS_AIN_STEER & 3]; sSum += adsV[ADS_AIN_STEER & 3]; sN++; }
    if (bN >= OVR_BASE_SAMPLES && sN >= OVR_BASE_SAMPLES) {
      bBaseline = bSum / bN; sBaseline = sSum / sN; ovrBaselined = true;
      Serial.printf("  [ovr] baseline brake %.3f  steer %.3f  (mean of %d, ads bad %lu)\n",
                    bBaseline, sBaseline, OVR_BASE_SAMPLES, (unsigned long)adsBad);
    }
  }
  if (engaged && ads_ok && ovrBaselined) {
    float bSense = adsV[ADS_AIN_BRAKE & 3];
    float sSense = adsV[ADS_AIN_STEER & 3];
    bool settling = nowMs < settleUntilMs;
    // 2026-09-20: whichever AIN actually carries brake also moves for OUR OWN
    // commanded brake almost as much as for a real foot press (measured:
    // AIN1 baseline ~3.30 -> ~2.7-2.8 while cmdBrake=1.0, vs ~2.4-2.5 for a
    // real press -- not cleanly separable by a threshold). The brief
    // OVR_SETTLE_MS window only covers the transient at a command CHANGE; a
    // HELD command outlasts it and reads as a real press. Fix: don't
    // evaluate the brake check at all while we're actively commanding
    // meaningful brake ourselves -- a driver's foot on top of our own
    // braking is a smaller concern than the override being unusable
    // whenever DBW brakes at all. Checking resumes the instant cmdBrake
    // drops back near zero.
    // 2026-11-02: replaced by the mismatch check (see BRAKE_EXP_* above):
    // no longer skipped while we brake; the expected self-shift is subtracted.
    bool brakeCmdActive = cmdBrake > 0.05f;    // kept for the [ads-dbg] tag only
    static float expPeak = 0; static uint32_t expPeakMs = 0;
    float expNow = brakeExpShift(cmdBrake);
    if (expNow >= expPeak || nowMs - expPeakMs > BRAKE_EXP_HOLD_MS) { expPeak = expNow; expPeakMs = nowMs; }
    float bPress = bBaseline - bSense;         // + = toward pressed (AIN0 falls when pressed)
    float bExcess = bPress - expPeak;          // press beyond what our own command explains
    // no compensation formula for steering -- CAPSTONECONTROLLER.ino's approach:
    // flat margin wide enough to clear the measured brake->steer coupling,
    // not a model of it (see STEER_OVR_DELTA comment above).
    bool brakeHit = !settling && (bExcess > BRAKE_OVR_DELTA || -bPress > BRAKE_OVR_DELTA);
    bool steerHit = !settling && STEER_OVR_ENABLED &&
                    fabsf(sSense - sBaseline) > STEER_OVR_DELTA;
    bOvrCount = brakeHit ? bOvrCount + 1 : 0;
    sOvrCount = steerHit ? sOvrCount + 1 : 0;
    bool brakeTrip = bOvrCount >= BRAKE_OVR_CONSEC;
    bool steerTrip = sOvrCount >= STEER_OVR_CONSEC;
    if (brakeTrip || steerTrip) {
#if ADS_OVERRIDE_ACTIVE
      trip = true;
      outputRest(); setRelays(false);
      Serial.printf("!! OVERRIDE: %s -> manual (brake %.3f/%.3f cmd %.2f exp %.3f  steer %.3f/%.3f)\n",
                    brakeTrip ? "brake pedal" : "steering force",
                    bSense, bBaseline, cmdBrake, expPeak, sSense, sBaseline);
      engaged = false;
#else
      Serial.printf("  [cal] would-trip (suppressed): %s (brake %.3f/%.3f  steer %.3f/%.3f)\n",
                    brakeTrip ? "brake pedal" : "steering force",
                    bSense, bBaseline, sSense, sBaseline);
      bOvrCount = 0; sOvrCount = 0;   // don't spam every tick once over threshold
#endif
    }
#if ADS_DEBUG
    { static uint32_t dbgMs = 0;
      if (nowMs - dbgMs > 200) {
        dbgMs = nowMs;
        Serial.printf("[ads-dbg]%s%s brake AIN%d %.3f base %.3f excess %.3f/%.2f%s cnt %d/%d   steer AIN%d %.3f base %.3f d %.3f/%.2f%s cnt %d/%d\n",
                      settling ? " [settling]" : "", brakeCmdActive ? " [cmdBrake]" : "",
                      ADS_AIN_BRAKE, bSense, bBaseline, bExcess, BRAKE_OVR_DELTA,
                      brakeHit ? " HIT" : "", bOvrCount, BRAKE_OVR_CONSEC,
                      ADS_AIN_STEER, sSense, sBaseline, fabsf(sSense - sBaseline), STEER_OVR_DELTA,
                      steerHit ? " HIT" : "", sOvrCount, STEER_OVR_CONSEC);
      }
    }
#endif
  }
#if ADS_DEBUG
  else if (engaged) {
    static uint32_t dbgMs2 = 0;
    if (nowMs - dbgMs2 > 1000) {
      dbgMs2 = nowMs;
      if (!ads_ok) Serial.println("[ads-dbg] ADS NOT DETECTED (ads_ok=false) -- override path is DEAD. Check wiring/addr on GPIO14/27.");
      else Serial.println("[ads-dbg] engaged but still in OVR_GRACE_MS window (baselining)...");
    }
  }
#endif
#endif // ADS_OVERRIDE

  // ---- disengaged: rest + relays off ----
  if (!engaged) {
    pidReset();
    targetSlewed = 0;
    outputRest();
    setRelays(false);
  } else {
    // ---- engaged ----
    // feedback watchdog: no closed loop without CAN angle
    if (TRIP_CAN_FEEDBACK_LOSS && (nowMs - lastAngleMs > FB_TIMEOUT_MS)) {
      trip = true;
      outputRest(); setRelays(false);
      Serial.println("!! TRIP: lost CAN 0x002 feedback -> disengaged. host: send engage 0 then 1.");
    } else {
      // host angle -> target (no stick deadzone: the host sends degrees), slew-limited
      targetDeg = cmdStick * STEER_MAX_DEG;
      float ds = targetDeg - targetSlewed;
      if (ds >  SETPOINT_SLEW_DPT) targetSlewed += SETPOINT_SLEW_DPT;
      else if (ds < -SETPOINT_SLEW_DPT) targetSlewed -= SETPOINT_SLEW_DPT;
      else targetSlewed = targetDeg;

      float err = targetSlewed - angleDeg;
      if (TRIP_ERR_ABS && (fabsf(err) > ERR_ABS_TRIP)) {
        trip = true; outputRest(); setRelays(false);
        Serial.println("!! TRIP: |error| huge -- feedback wrong? flip FEEDBACK_SIGN.");
      } else {
        // FEED-FORWARD: stick -> steering offset directly (immediate, proportional).
        float ff = FF_CNT_PER_DEG * respScale * targetSlewed;
        if (ff >  satNow) ff =  satNow;
        if (ff < -satNow) ff = -satNow;
        // PID TRIM in the remaining headroom.
        float head = satNow - fabsf(ff); if (head < 0) head = 0;
        float trimU = pidStep(targetSlewed, angleDeg, dt, KP * respScale, head);
        float uTarget = ff + trimU;
        if (uTarget >  satNow) uTarget =  satNow;
        if (uTarget < -satNow) uTarget = -satNow;
        // slew the TOTAL output
        float d = uTarget - lastOut;
        if (d >  OUT_SLEW_CNT) uTarget = lastOut + OUT_SLEW_CNT;
        if (d < -OUT_SLEW_CNT) uTarget = lastOut - OUT_SLEW_CNT;
        lastOut = uTarget;
        float u = uTarget;

        // runaway guard
        bool saturated = fabsf(u) >= satNow * 0.98f;
        if (saturated && fabsf(err) > prevAbsErr + 0.5f) runawayCount++; else runawayCount = 0;
        prevAbsErr = fabsf(err);
        // non-convergence guard
        float ae = fabsf(err);
        if (ae > NONCONV_DEG) {
          if (nonconvStartMs == 0) { nonconvStartMs = nowMs; nonconvBestErr = ae; }
          else if (ae < nonconvBestErr - 1.0f) { nonconvBestErr = ae; nonconvStartMs = nowMs; }
        } else { nonconvStartMs = 0; nonconvBestErr = 1e9; }

        bool nonconvTrip = NONCONV_ENABLED && nonconvStartMs && (nowMs - nonconvStartMs > NONCONV_MS);
        if (TRIP_RUNAWAY && (runawayCount > RUNAWAY_TICKS)) {
          trip = true; outputRest(); setRelays(false);
          Serial.println("!! TRIP: runaway (saturated, diverging). flip FEEDBACK_SIGN.");
        } else if (nonconvTrip) {
          trip = true; outputRest(); setRelays(false);
          Serial.println("!! TRIP: not converging -- wheels blocked / parked car? (set NONCONV_ENABLED 0 to allow)");
        } else {
          float uv = u * (VFS / 4096.0f);
          float a1 = lrp(ACCEL1_0, ACCEL1_100, cmdAccel), a2 = lrp(ACCEL2_0, ACCEL2_100, cmdAccel);
          float b1 = lrp(BRAKE1_0, BRAKE1_100, cmdBrake), b2 = lrp(BRAKE2_0, BRAKE2_100, cmdBrake);
          sendVolt(STEER_CENTER + uv, STEER_CENTER - uv, a1, a2, b1, b2);
          setRelays(true);
        }
      }
    }
  }

#if CAL_LOG_ENABLED
  calSerialCommands(engaged);
  if (calLogFile && engaged && nowMs - lastCalLogMs > CAL_LOG_PERIOD_MS) {
    lastCalLogMs = nowMs;
    calSize += calLogFile.printf("%lu,%.2f,%.2f,%.1f,%.1f,%.1f,%.3f,%.3f\n",
                                 nowMs, cmdAccel, cmdBrake, targetDeg, lastOut, angleDeg,
                                 adsV[ADS_AIN_BRAKE & 3], adsV[ADS_AIN_STEER & 3]);
    if (calSize >= CAL_LOG_MAX_BYTES) {
      calLogFile.close();
      Serial.println(F("  [cal] /cal.csv FULL -- logging paused. send 'd' to dump, then 'x' to erase"));
    }
  }
  if (calLogFile && nowMs - lastCalFlushMs > 1000) {   // bound data loss, don't flush every tick
    lastCalFlushMs = nowMs;
    calLogFile.flush();
  }
#endif

  // ---- compact host telemetry @ TELEM_HZ (machine-only; the human status below stays 2 Hz) ----
  //   $T,<S|D|T>,<angleDeg>,<targetDeg>,<relays 0/1>,<accel>,<brake>,<canAgeMs>,<adsBrakeV>*HH
  // 2026-12-03: + adsBrakeV (brake-pedal sensor, ADS AIN0, -1 if no ADS) so the host gets it at
  // 20 Hz instead of only in the 2 Hz [ADS] text line; car_serial.py converts it to pedal 0..1.
  // ~6 bytes more per frame; the frame stays well under the 128-byte UART FIFO, so printf
  // doesn't block the 100 Hz loop. Steering torque (AIN3) stays in the 2 Hz [ADS] line.
#if TELEM_HZ > 0
  static uint32_t lastTelemMs = 0;
  if (nowMs - lastTelemMs >= 1000 / TELEM_HZ) {
    // advance in fixed steps so the average rate is exactly TELEM_HZ despite
    // 10 ms tick jitter; resync if we ever fall a whole period behind
    lastTelemMs += 1000 / TELEM_HZ;
    if (nowMs - lastTelemMs >= 1000 / TELEM_HZ) lastTelemMs = nowMs;
    char body[72];
    snprintf(body, sizeof body, "T,%c,%.1f,%.1f,%d,%.2f,%.2f,%lu,%.3f",
             trip ? 'T' : engaged ? 'D' : 'S', angleDeg, targetSlewed, relaysEngaged ? 1 : 0,
             cmdAccel, cmdBrake, (unsigned long)(nowMs - lastAngleMs),
             ads_ok ? adsV[ADS_AIN_BRAKE & 3] : -1.0f);
    uint8_t sum = 0;
    for (const char *p = body; *p; p++) sum ^= (uint8_t)*p;
    Serial.printf("$%s*%02X\n", body, sum);
  }
#endif

  // ---- status @ 2 Hz ----
  if (nowMs - lastPrintMs > 500) {
    lastPrintMs = nowMs;
    const char *st = trip ? "TRIP" : engaged ? "DBW " : "SAFE";
    Serial.printf("[%s] host %s (%lu ok %lu bad)  resp %.2f  tgt %+.1f/%.1f  ang %.1f (%lu fr, age %lums)  err %+.1f  u %+.1f  acc %.2f brk %.2f  relays %s\n",
                  st, padLive ? "ok" : "--", (unsigned long)serFrames, (unsigned long)serBad, respScale, targetDeg, targetSlewed, angleDeg,
                  angleFrames, nowMs - lastAngleMs,
                  targetSlewed - angleDeg, lastOut, cmdAccel, cmdBrake,
                  relaysEngaged ? "ON" : "off");
#if ADS_MONITOR
    Serial.printf("[ADS] AIN0 %.3f  AIN1 %.3f  AIN2 %.3f  AIN3 %.3f  (ok:%d)\n",
                  adsV[0], adsV[1], adsV[2], adsV[3], ads_ok);
#else
    if (ads_ok)
      Serial.printf("[ADS] brake(AIN%d) %.3f  steer(AIN%d) %.3f  ads bad %lu\n",
                    ADS_AIN_BRAKE, adsV[ADS_AIN_BRAKE & 3], ADS_AIN_STEER, adsV[ADS_AIN_STEER & 3], (unsigned long)adsBad);
#endif
  }
}
