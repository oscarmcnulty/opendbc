from collections import deque

from opendbc.car import structs, Bus
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volvo.values import DBC, CarControllerParams, VolvoSPAPlatformConfig, CAR
from opendbc.car.interfaces import CarStateBase

STEER_RATE_DEG_PER_COUNT = 0.45

GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType

# main-bus SPEED (0x60) is raw counts in the DBC; measured against GPS ground speed
SPEED_TO_MS = 0.003977

# native rest value of ACCELERATOR_PEDAL_POS, per PT DBC (they are different messages)
GAS_IDLE_CMA = 20
GAS_IDLE_SPA = 0


class SteerTorqueInertiaComp:
  """Removes the torque the sensor reads from the wheel's own inertia when the PSCM accelerates it.

  With hands off, the PSCM snapping the wheel (up to ~135 deg/s, stopped within ~40 ms) reads 5-8
  counts on STEERING_DRIVER_INPUT, which aborted lateral maneuvers as "steering pressed" while the
  car's own hands-on flag read hands off. Fitted on hands-off maneuver data: torque ~= INERTIA_K *
  wheel acceleration. The acceleration estimate needs future rate samples, so the torque is
  delayed by DELAY frames to line up with it (routes 00000078, 00000079, 0000007a).
  """
  def __init__(self, k: float, delay: int, dt: float = 0.01):
    self.k, self.delay, self.dt = k, delay, dt
    self.rates: deque[float] = deque(maxlen=5)
    self.torques: deque[float] = deque(maxlen=delay + 1)

  def update(self, steering_torque: float, steering_rate: float) -> float:
    if not self.rates:  # seed with the first sample so a wheel already turning isn't read as accelerating
      self.rates.extend([steering_rate] * 5)
      self.torques.extend([steering_torque] * (self.delay + 1))
    self.rates.append(steering_rate)
    self.torques.append(steering_torque)
    r = list(self.rates)
    smooth_now, smooth_prev = sum(r[2:5]) / 3, sum(r[0:3]) / 3
    accel = (smooth_now - smooth_prev) / (2 * self.dt)
    return self.torques[0] - self.k * accel


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.is_spa = isinstance(CAR(CP.carFingerprint).config, VolvoSPAPlatformConfig)
    self.cruise_enabled_prev = False
    self.cruise_last_disabled_frame = 0
    self.cruise_double_tap_active = False
    self.gas_pressed_prev = False
    self.CC_frame = 0 # CarController frame
    self.dispatch_lca_2_msg = False
    self.msg_pscm = {}
    self.steer_inertia_comp = SteerTorqueInertiaComp(CarControllerParams.STEER_INERTIA_K, CarControllerParams.STEER_INERTIA_DELAY)
    self.msg_lca = {}
    self.msg_lca_2 = {}
    self.msg_lca_3 = {}
    self.msg_gear_position = {}
    self.pilot_assist_engaged = False
    self.msg_lca_5 = {}  # Formerly msg_speed_1
    self.msg_speed = {}
    self.msg_speed_2 = {}
    self.msg_0x1a = {}
    self.msg_egsm = {}
    self.msg_pscm_related = {}
    self.msg_lca_4 = {}
    self.msg_lca_6 = {}
    self.msg_lca_7 = {}
  def update(self, can_parsers) -> structs.CarState:
    cp_main = can_parsers[Bus.main]
    cp_pt = can_parsers[Bus.pt]
    cp_party = can_parsers[Bus.party]
    ret = structs.CarState()

    # car speed
    # SPEED on the main bus, not BUS1_SPEED on the PT bus: the main bus is identical
    # across harnesses, while which car bus lands on PT (bus 1) is not, and the PT DBC
    # in use depends on the fingerprint. Regressed against GPS ground speed over two
    # routes on different harnesses: r=0.99989 both, residual sd 0.35-0.40 km/h.
    ret.vEgoRaw = cp_main.vl["SPEED"]["SPEED"] * SPEED_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.vEgoRaw <= 0.1 # 0.1 m/s

    # gas
    # The two ECM_1 messages are different signals on different networks, each with its
    # own native rest value: the CMA one floors at 20, the SPA one at 0. Compare against
    # the right idle baseline rather than a shared constant.
    gas_idle = GAS_IDLE_SPA if self.is_spa else GAS_IDLE_CMA
    ret.gasPressed = cp_pt.vl["ECM_1"]["ACCELERATOR_PEDAL_POS"] > gas_idle + 1 # + 1 tolerance

    # brake
    #ret.brakePressed = bool(cp_main.vl["LCA_2"]["BRAKE_PEDAL_PRESSED_A"] or cp_main.vl["LCA_2"]["BRAKE_PEDAL_PRESSED_B"])
    # BRAKE_PEDAL_PRESSED_A goes active when user starts pressing brake pedal, but no brake light is on yet due to tolerance
    # BRAKE_PEDAL_PRESSED_B goes active when when the brake pedal is pressed above minimum threshold, brake light is on
    ret.brakePressed = cp_main.vl["LCA_2"]["BRAKE_PEDAL_PRESSED_B"] == 1
    ret.parkingBrake = False # TODO: add parking brake

    # stability control - becomes true when ESC intervenes (e.g., aquaplaning)
    ret.espActive = cp_main.vl["LCA_2"]["ESC_ACTUATING"] == 1 and cp_main.vl["LCA_2"]["ESC_ELIGIBLE"] == 1

    # steering wheel
    ret.steeringAngleDeg = cp_party.vl['PSCM']['PSCM_ANGLE_SENSOR'] # openpilot expects a negative value for a right turn
    #ret.steeringAngleDeg = cp_party.vl['SAS']['SAS_ANGLE_SENSOR']
    # SAS_RATE_OF_CHANGE is raw counts in the DBC. Fitted against d/dt of PSCM_ANGLE_SENSOR on
    # route 00000073--218df1c998: corr 0.98, ~0.45 deg/s per count, same sign as the angle.
    ret.steeringRateDeg = cp_party.vl['SAS']['SAS_RATE_OF_CHANGE'] * STEER_RATE_DEG_PER_COUNT

    # Driver steering torque feedback (used for driver override detection)
    ret.steeringTorque = -cp_party.vl['DRIVER_INPUT']['STEERING_DRIVER_INPUT']  # Car right turn is negative, openpilot right turn is positive
    # Wheel-inertia torque removed first (see SteerTorqueInertiaComp), then debounced like Tesla's:
    # single-frame blips above the threshold were ~2/3 of press events while engaged
    driver_torque = self.steer_inertia_comp.update(ret.steeringTorque, ret.steeringRateDeg)
    ret.steeringPressed = self.update_steering_pressed(abs(driver_torque) > CarControllerParams.STEER_THRESHOLD, 5)

    # EPS status - placeholder until actual signal is found
    self.eps_active = True  # Assume EPS is active for now

    # cruise - double-tap detection (on-off-on within 500ms/50 frames / 1000ms/100 frames)
    if self.is_spa:
      # SPA: byte 0 bit 1, inverted (0 = cruise on, 1 = cruise off)
      cruise_raw = cp_pt.vl["BUS1_CRUISE_CONTROL"]["CRUISE_CONTROL_SPA_ENABLED"] == 1
    else:
      # CMA: two separate boolean signals
      cruise_raw = cp_pt.vl["BUS1_CRUISE_CONTROL"]["CRUISE_CONTROL_ENABLED"] == 1 or cp_pt.vl["BUS1_CRUISE_CONTROL"]["CRUISE_CONTROL_ENABLED_IDLE_TRAFFIC"] == 1

    # Check if double-tap cruise feature is enabled (bit 6 of alternativeExperience)
    use_double_tap = bool(self.CP.alternativeExperience & 64)

    if use_double_tap:
      # Detect on-off-on double-tap pattern
      if cruise_raw and not self.cruise_enabled_prev:
        # Just turned ON - check if we turned OFF recently (within 100 frames = 1000ms)
        if self.CC_frame - self.cruise_last_disabled_frame <= 100:
          self.cruise_double_tap_active = True
      elif not cruise_raw and self.cruise_enabled_prev:
        # Just turned OFF - clear the double-tap flag
        self.cruise_last_disabled_frame = self.CC_frame
        self.cruise_double_tap_active = False

    # cruiseState.enabled always reflects raw car state (must match panda safety)
    # blockPcmEnable prevents openpilot engagement until double-tap detected
    ret.cruiseState.enabled = cruise_raw
    ret.blockPcmEnable = use_double_tap and not self.cruise_double_tap_active

    self.cruise_enabled_prev = cruise_raw
    self.gas_pressed_prev = ret.gasPressed
    ret.cruiseState.available = True  # TODO: Determine actual availability
    ret.cruiseState.speed = 0  # TODO: Find cruise set speed (not required for lateral control)
    ret.cruiseState.nonAdaptive = False
    ret.cruiseState.standstill = ret.standstill # False # Todo: Find cruise control standstill signal

    # gear
    gearPosition = cp_main.vl['GEAR_POSITION']['GEAR_POSITION'] # 0: P; 1: R; 2: N; 3: D; 4: B;
    if gearPosition == 0:
      ret.gearShifter = GearShifter.park
    elif gearPosition == 1:
      ret.gearShifter = GearShifter.reverse
    elif gearPosition == 2:
      ret.gearShifter = GearShifter.neutral
    elif gearPosition == 3:
      ret.gearShifter = GearShifter.drive
    elif gearPosition == 4:
      ret.gearShifter = GearShifter.drive

    # blinkers TODO FlexRay
    ret.leftBlinker = False
    ret.rightBlinker = False

    # lock info TODO FlexRay
    ret.doorOpen = False # TODO: add door open
    ret.seatbeltUnlatched = False # TODO: add seatbelt unlatched

    # Store entire message dictionaries
    self.msg_pscm = cp_party.vl['PSCM']
    self.msg_lca = cp_main.vl['LCA']
    self.msg_lca_2 = cp_main.vl['LCA_2']
    self.msg_lca_3 = cp_main.vl['LCA_3']
    self.msg_lca_4 = cp_main.vl['LCA_4']
    self.msg_lca_5 = cp_main.vl['LCA_5']
    self.msg_lca_6 = cp_main.vl['LCA_6']
    self.msg_lca_7 = cp_main.vl['LCA_7']
    self.msg_speed = cp_main.vl['SPEED']
    self.msg_speed_2 = cp_main.vl['SPEED_2']
    self.msg_gear_position = cp_main.vl['GEAR_POSITION']
    self.msg_egsm = cp_party.vl['EGSM']
    self.msg_pscm_related = cp_party.vl['PSCM_RELATED']

    self.pilot_assist_engaged = cp_main.vl['LCA_2']['PILOT_ASSIST_ENGAGED'] == 1
    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.main: CANParser(DBC[CP.carFingerprint][Bus.main], [], 0),
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 1),
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], 2),
    }
