#!/usr/bin/env python3
"""GPS desires: request turns and lane changes at GPS points listed in a CSV file.

Shared by every driving model process (selfdrive/modeld/modeld.py, frogpilot/classic_modeld/classic_modeld.py
and frogpilot/tinygrad_modeld/tinygrad_modeld.py). Each one subscribes to GPS_DESIRE_SERVICES, calls
GpsDesires.update_from_sm(sm) once per loop, and passes the result to DesireHelper.update(..., gps_signal=...),
which applies the safety checks.
"""
import csv
import time
from pathlib import Path

import numpy as np

from cereal import log
from openpilot.common.swaglog import cloudlog

# The CSV needs the columns latitude,longitude,signal. Signals use the log.Desire values:
#   0 = none, 1 = turnLeft, 2 = turnRight, 3 = laneChangeLeft, 4 = laneChangeRight
# The first file below that exists is used. With no file, or no nonzero signals in it, the feature is off.
# Requests go through DesireHelper, which applies the safety checks.
GPS_DESIRE_PATHS = (
  Path('/data/gps_desires.csv'),
  Path(__file__).parent / 'gps_desires.csv',
  Path(__file__).parent / '2-24.csv',
)
GPS_DESIRE_ENTER_RADIUS = 5.0     # m, a point triggers when the car gets this close
GPS_DESIRE_EXIT_RADIUS = 10.0     # m, a triggered point stays active until the car is this far away
GPS_DESIRE_COOLDOWN = 15.0        # s, a released point can't trigger again for this long
GPS_DESIRE_MAX_ACCURACY = 5.0     # m, GPS fixes with a worse horizontal accuracy are ignored
GPS_DESIRE_MAX_FIX_AGE = 2.5      # s, the raw GPS fix must be at least this recent
GPS_DESIRE_RELOAD_INTERVAL = 5.0  # s, how often the CSV is checked for changes
GPS_DESIRE_LOG_INTERVAL = 5.0     # s, minimum time between "ignored" log messages
GPS_DESIRE_STATUS_INTERVAL = 60.0 # s, how often a status line is logged while points are loaded
GPS_SERVICES = ("gpsLocationExternal", "gpsLocation")  # ublox and qcom receivers
GPS_DESIRE_SERVICES = ("liveLocationKalman", *GPS_SERVICES)  # add these to the model process's SubMaster
GPS_DESIRE_NAMES = {
  log.Desire.turnLeft: "turnLeft",
  log.Desire.turnRight: "turnRight",
  log.Desire.laneChangeLeft: "laneChangeLeft",
  log.Desire.laneChangeRight: "laneChangeRight",
}
METERS_PER_DEG_LAT = 110540.0
METERS_PER_DEG_LON = 111320.0  # at the equator, scaled by cos(latitude)


def get_gps_fix(sm, now: float) -> tuple[float, float, float | None] | None:
  """Returns (latitude, longitude, horizontal accuracy in meters), or None without a usable fix.
  The accuracy is None when the receiver doesn't report one (qcomgpsd on the comma 3X never sets it)"""
  location = sm['liveLocationKalman']
  if not (sm.alive['liveLocationKalman'] and sm.valid['liveLocationKalman'] and location.gpsOK and location.positionGeodetic.valid):
    return None

  # locationd's position has no usable accuracy estimate, so use the latest fix from the GPS receiver
  seen = [s for s in GPS_SERVICES if sm.seen[s]]
  if not seen:
    return None
  gps_service = max(seen, key=lambda s: sm.recv_time[s])
  if now - sm.recv_time[gps_service] > GPS_DESIRE_MAX_FIX_AGE or not sm[gps_service].hasFix:
    return None

  position = location.positionGeodetic.value
  if len(position) < 2:
    return None
  accuracy = float(sm[gps_service].horizontalAccuracy)
  return float(position[0]), float(position[1]), accuracy if accuracy > 0. else None


def format_accuracy(accuracy: float | None) -> str:
  return "not reported" if accuracy is None else f"{accuracy:.1f} m"


class GpsDesires:
  def __init__(self, paths=GPS_DESIRE_PATHS):
    self.paths = paths
    self.source: tuple | None | bool = False  # False forces the first load to run and log
    self.next_reload_check = 0.
    self.next_ignored_log = 0.
    self.disabled = False
    self.next_status_log = 0.
    self.set_points([], None)

  def set_points(self, points: list[tuple[int, float, float, int]], path: Path | None) -> None:
    self.path = path
    self.lines = np.array([p[0] for p in points], dtype=np.int64)
    self.lats = np.array([p[1] for p in points], dtype=np.float64)
    self.lons = np.array([p[2] for p in points], dtype=np.float64)
    self.signals = np.array([p[3] for p in points], dtype=np.int64)
    self.cooldown_until = np.zeros(len(points), dtype=np.float64)
    self.active = -1

  @staticmethod
  def read_points(path: Path) -> list[tuple[int, float, float, int]]:
    """Returns (line number, latitude, longitude, signal) for each row with a nonzero signal"""
    points = []
    with open(path, newline='', encoding='utf-8-sig') as f:
      reader = csv.DictReader(f)
      if reader.fieldnames is None:
        return points  # empty file

      columns = {name.strip().lower(): name for name in reader.fieldnames if name is not None}
      missing = {'latitude', 'longitude', 'signal'} - columns.keys()
      if missing:
        raise ValueError(f"missing column(s): {', '.join(sorted(missing))}")

      for row in reader:
        values = [(row[columns[key]] or '').strip() for key in ('latitude', 'longitude', 'signal')]
        if not any(values):
          continue  # blank row
        try:
          latitude, longitude, signal_value = (float(v) for v in values)
        except ValueError as e:
          raise ValueError(f"line {reader.line_num}: {e}") from e

        signal = int(signal_value)
        if signal != signal_value or not (0 <= signal <= 4):
          raise ValueError(f"line {reader.line_num}: signal must be 0, 1, 2, 3 or 4")
        if not (np.isfinite(latitude) and np.isfinite(longitude) and abs(latitude) <= 90. and abs(longitude) <= 180.):
          raise ValueError(f"line {reader.line_num}: latitude/longitude out of range")
        if signal != 0:
          points.append((reader.line_num, latitude, longitude, signal))
    return points

  def find_source(self) -> tuple | None:
    for path in self.paths:
      try:
        stat = path.stat()
      except OSError:
        continue
      return path, stat.st_mtime_ns, stat.st_size
    return None

  def maybe_reload(self, now: float) -> None:
    if now < self.next_reload_check:
      return
    self.next_reload_check = now + GPS_DESIRE_RELOAD_INTERVAL

    source = self.find_source()
    if source == self.source:
      return
    self.source = source

    if source is None:
      self.set_points([], None)
      cloudlog.warning("gps_desires: no CSV file found, GPS desires are off")
      return

    path = source[0]
    try:
      points = self.read_points(path)
    except Exception as e:
      self.set_points([], None)
      cloudlog.error(f"gps_desires: couldn't load {path}, GPS desires are off: {e}")
      return

    self.set_points(points, path)
    cloudlog.warning(f"gps_desires: loaded {len(points)} point(s) with a nonzero signal from {path}")

  def distances(self, latitude: float, longitude: float) -> np.ndarray:
    dx = (self.lons - longitude) * METERS_PER_DEG_LON * np.cos(np.radians(latitude))
    dy = (self.lats - latitude) * METERS_PER_DEG_LAT
    return np.hypot(dx, dy)

  def release(self, now: float) -> None:
    if self.active >= 0:
      self.cooldown_until[self.active] = now + GPS_DESIRE_COOLDOWN
      self.active = -1

  def update(self, now: float, fix: tuple[float, float, float | None] | None) -> int:
    """Returns the signal of the active GPS point, or 0 (log.Desire.none)"""
    self.maybe_reload(now)
    if self.signals.size == 0:
      return log.Desire.none

    if fix is None:
      self.release(now)
      return log.Desire.none

    latitude, longitude, accuracy = fix
    distances = self.distances(latitude, longitude)

    # Without a reported accuracy, rely on the receiver's hasFix and locationd's gpsOK checks in get_gps_fix()
    if accuracy is not None and accuracy > GPS_DESIRE_MAX_ACCURACY:
      self.release(now)
      if now >= self.next_ignored_log and np.min(distances) <= GPS_DESIRE_ENTER_RADIUS:
        self.next_ignored_log = now + GPS_DESIRE_LOG_INTERVAL
        cloudlog.warning(f"gps_desires: at a GPS point, but ignoring it because GPS accuracy is {accuracy:.1f} m " +
                         f"(limit {GPS_DESIRE_MAX_ACCURACY:.1f} m)")
      return log.Desire.none

    if self.active >= 0:
      if distances[self.active] <= GPS_DESIRE_EXIT_RADIUS:
        return int(self.signals[self.active])
      self.release(now)

    candidates = np.flatnonzero((distances <= GPS_DESIRE_ENTER_RADIUS) & (self.cooldown_until <= now))
    if candidates.size == 0:
      return log.Desire.none

    self.active = int(candidates[np.argmin(distances[candidates])])
    signal = int(self.signals[self.active])
    cloudlog.warning(f"gps_desires: triggered line {self.lines[self.active]} of {self.path} ({GPS_DESIRE_NAMES[signal]}) " +
                     f"at {distances[self.active]:.1f} m, GPS accuracy {format_accuracy(accuracy)}")
    return signal

  def update_from_sm(self, sm) -> int:
    """Called once per model loop. Returns the GPS signal to pass to DesireHelper.update()"""
    if self.disabled:
      return log.Desire.none
    try:
      now = time.monotonic()
      fix = get_gps_fix(sm, now)
      signal = self.update(now, fix)
      if self.signals.size and now >= self.next_status_log:
        self.next_status_log = now + GPS_DESIRE_STATUS_INTERVAL
        gps = "no usable GPS fix" if fix is None else f"GPS fix OK, accuracy {format_accuracy(fix[2])}"
        cloudlog.warning(f"gps_desires: status: {self.signals.size} point(s) from {self.path}, {gps}")
      return signal
    except Exception:
      # Never let GPS desires take the driving model down. Turn the feature off until the next restart instead
      cloudlog.exception("gps_desires: update failed, GPS desires are off until openpilot restarts")
      self.disabled = True
      return log.Desire.none
