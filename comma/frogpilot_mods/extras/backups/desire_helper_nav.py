from cereal import log
from openpilot.common.conversions import Conversions as CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.

# GPS desires: gps_signal comes from selfdrive/modeld/modeld.py and uses the log.Desire values
# (0 = none, 1 = turnLeft, 2 = turnRight, 3 = laneChangeLeft, 4 = laneChangeRight).
# A GPS lane change request acts like a blinker and is held for a while after the car leaves the GPS point,
# so FrogPilot's lane change delay or a blind spot can clear first.
GPS_LANE_CHANGE_HOLD_MIN = 8.0     # seconds
GPS_LANE_CHANGE_HOLD_MARGIN = 2.0  # seconds added to FrogPilot's lane change delay when that is longer

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.none,
    LaneChangeState.laneChangeFinishing: log.Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeRight,
  },
}

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

GPS_LANE_CHANGE_DIRECTIONS = {
  log.Desire.laneChangeLeft: LaneChangeDirection.left,
  log.Desire.laneChangeRight: LaneChangeDirection.right,
}

GPS_TURN_DIRECTIONS = {
  log.Desire.turnLeft: TurnDirection.turnLeft,
  log.Desire.turnRight: TurnDirection.turnRight,
}

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.keep_pulse_timer = 0.0
    self.prev_one_blinker = False
    self.desire = log.Desire.none

    # FrogPilot variables
    self.lane_change_completed = False

    self.lane_change_wait_timer = 0
    self.turn_direction = TurnDirection.none

    # GPS desires
    self.gps_hold_direction = LaneChangeDirection.none
    self.gps_hold_timer = 0.0
    self.gps_lane_change_suppressed = False

  def end_gps_lane_change(self, gps_lane_change_raw):
    # Drop any held GPS request. While the car is still at the GPS point, don't let it request again
    self.gps_hold_direction = LaneChangeDirection.none
    self.gps_hold_timer = 0.0
    if gps_lane_change_raw != LaneChangeDirection.none:
      self.gps_lane_change_suppressed = True

  def update(self, carstate, lateral_active, lane_change_prob, frogpilotPlan, frogpilot_toggles, gps_signal=log.Desire.none):
    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < frogpilot_toggles.minimum_lane_change_speed

    # GPS lane change requests (signals 3 and 4)
    gps_lane_change_raw = GPS_LANE_CHANGE_DIRECTIONS.get(gps_signal, LaneChangeDirection.none)
    if gps_lane_change_raw == LaneChangeDirection.none:
      self.gps_lane_change_suppressed = False
    gps_lane_change = LaneChangeDirection.none if self.gps_lane_change_suppressed else gps_lane_change_raw

    if self.gps_hold_direction != LaneChangeDirection.none:
      if gps_lane_change == self.gps_hold_direction:
        self.gps_hold_timer = 0.0
      else:
        self.gps_hold_timer += DT_MDL
        if self.gps_hold_timer > max(GPS_LANE_CHANGE_HOLD_MIN, frogpilot_toggles.lane_change_delay + GPS_LANE_CHANGE_HOLD_MARGIN):
          self.end_gps_lane_change(gps_lane_change_raw)

    gps_left = LaneChangeDirection.left in (gps_lane_change, self.gps_hold_direction)
    gps_right = LaneChangeDirection.right in (gps_lane_change, self.gps_hold_direction)
    gps_active = gps_left or gps_right

    # Physical blinkers combined with GPS requests. Only used for lane changes
    left_blinker = carstate.leftBlinker or gps_left
    right_blinker = carstate.rightBlinker or gps_right
    one_blinker = left_blinker != right_blinker

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or not frogpilot_toggles.lane_changes:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      if gps_active:
        self.end_gps_lane_change(gps_lane_change_raw)
    else:
      # LaneChangeState.off
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_ll_prob = 1.0
        self.lane_change_wait_timer = 0.0

        # Hold a GPS request after the car leaves the GPS point, unless the driver is using a blinker
        if gps_lane_change != LaneChangeDirection.none and not (carstate.leftBlinker or carstate.rightBlinker):
          self.gps_hold_direction = gps_lane_change
          self.gps_hold_timer = 0.0

      # LaneChangeState.preLaneChange
      elif self.lane_change_state == LaneChangeState.preLaneChange:
        self.lane_change_wait_timer += DT_MDL

        # Set lane change direction
        self.lane_change_direction = LaneChangeDirection.left if \
          left_blinker else LaneChangeDirection.right

        torque_applied = carstate.steeringPressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        if torque_applied:
          self.lane_change_wait_timer = frogpilot_toggles.lane_change_delay
        else:
          desired_lane_width = frogpilotPlan.laneWidthLeft if left_blinker else frogpilotPlan.laneWidthRight
          lane_available = desired_lane_width >= frogpilot_toggles.lane_detection_width or not frogpilot_toggles.lane_detection
          torque_applied = lane_available and self.lane_change_wait_timer >= frogpilot_toggles.lane_change_delay and frogpilot_toggles.nudgeless

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        if not one_blinker or below_lane_change_speed or self.lane_change_completed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          if gps_active:
            self.end_gps_lane_change(gps_lane_change_raw)
        elif torque_applied and not blindspot_detected:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_completed = frogpilot_toggles.one_lane_change
          self.lane_change_wait_timer = 0.0
          if gps_active:
            self.end_gps_lane_change(gps_lane_change_raw)

      # LaneChangeState.laneChangeStarting
      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        # fade out over .5s
        self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)

        # 98% certainty
        if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
          self.lane_change_state = LaneChangeState.laneChangeFinishing

      # LaneChangeState.laneChangeFinishing
      elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
        # fade in laneline over 1s
        self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)

        if self.lane_change_ll_prob > 0.99:
          self.lane_change_direction = LaneChangeDirection.none
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
          else:
            self.lane_change_state = LaneChangeState.off

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    self.lane_change_completed &= one_blinker
    self.prev_one_blinker = one_blinker

    # GPS turns (signals 1 and 2) have their own checks, and a physical blinker the other way blocks them
    gps_turn = GPS_TURN_DIRECTIONS.get(gps_signal, TurnDirection.none)
    gps_turn_blocked = ((gps_turn == TurnDirection.turnLeft and carstate.rightBlinker) or
                        (gps_turn == TurnDirection.turnRight and carstate.leftBlinker))
    gps_turn_allowed = (gps_turn != TurnDirection.none and not gps_turn_blocked and lateral_active and
                        below_lane_change_speed and not carstate.standstill)

    # FrogPilot's own turn desires only use the physical blinkers, so a GPS lane change is never treated as a turn
    one_physical_blinker = carstate.leftBlinker != carstate.rightBlinker

    if gps_turn_allowed:
      self.turn_direction = gps_turn
      self.desire = TURN_DESIRES[self.turn_direction]
    elif one_physical_blinker and below_lane_change_speed and not carstate.standstill and frogpilot_toggles.use_turn_desires:
      self.turn_direction = TurnDirection.turnLeft if carstate.leftBlinker else TurnDirection.turnRight
      self.desire = TURN_DESIRES[self.turn_direction]
    else:
      self.turn_direction = TurnDirection.none
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]

    # Send keep pulse once per second during LaneChangeStart.preLaneChange
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none
