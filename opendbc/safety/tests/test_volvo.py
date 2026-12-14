#!/usr/bin/env python3
import os
import tempfile
import unittest
import numpy as np

from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.volvo.carcontroller import get_safety_CP
from opendbc.car.volvo.values import CAR, CarControllerParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import away_round
from opendbc import DBC_PATH

MSG_DRIVER_INPUT = 0x15
MSG_PSCM = 0x16
MSG_PSCM_RELATED = 0x17
MSG_LCA_3 = 0x57
MSG_LCA = 0x58
MSG_LCA_5 = 0x67
MSG_LCA_2 = 0x69
MSG_LCA_4 = 0x90
MSG_LCA_7 = 0x92
MSG_LCA_6 = 0x97

VOLVO_SPEED_TO_MS = 0.003977
ANGLE_DEG_PER_CAN = 0.05596
LCA_5_STOCK_INACTIVE = 14848 * ANGLE_DEG_PER_CAN  # 0x3A00, relayed from stock while not steering
# Safety stores speed at 1 mm/s and computes in float32: at 1 m/s that moves the limits ~0.1%
LIMIT_MARGIN = 0.003


def combined_dbc(pt_dbc: str) -> str:
  # The safety test harness reads every checked msg from one DBC: join the mid (main/party) and PT DBCs
  path = os.path.join(tempfile.gettempdir(), f"volvo_mid_1_{pt_dbc}_safety_test.dbc")
  with open(path, "w") as out:
    for name in ("volvo_mid_1", pt_dbc):
      with open(os.path.join(DBC_PATH, name + ".dbc")) as f:
        out.write(f.read() + "\n")
  return path


def round_angle(angle_deg, can_offset=0):
  # LCA_5_STEER is plain two's complement at 0.05596 deg, so 0 is representable
  return (away_round(angle_deg / ANGLE_DEG_PER_CAN) + can_offset) * ANGLE_DEG_PER_CAN


class TestVolvoSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest):
  # TX on bus 2 (to the PSCM side) for the LCA family, bus 0 for relayed PSCM messages
  TX_MSGS = [[MSG_LCA, 2], [MSG_PSCM, 0], [MSG_LCA_3, 2], [MSG_LCA_2, 2], [MSG_LCA_4, 2],
             [MSG_LCA_5, 2], [MSG_LCA_6, 2], [MSG_LCA_7, 2], [MSG_PSCM_RELATED, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_PSCM, MSG_PSCM_RELATED),
                             2: (MSG_LCA, MSG_LCA_3, MSG_LCA_2, MSG_LCA_4, MSG_LCA_5, MSG_LCA_6, MSG_LCA_7)}
  FWD_BLACKLISTED_ADDRS = {0: [MSG_LCA, MSG_LCA_3, MSG_LCA_2, MSG_LCA_4, MSG_LCA_5, MSG_LCA_6, MSG_LCA_7],
                           2: [MSG_PSCM, MSG_PSCM_RELATED]}

  SAFETY_MODEL = CarParams.SafetyModel.volvo
  PT_DBC: str
  PLATFORM: CAR

  STANDSTILL_THRESHOLD = 0.1
  STEER_ANGLE_MAX = CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX  # deg
  DEG_TO_CAN = 1 / ANGLE_DEG_PER_CAN
  LATERAL_FREQUENCY = 50  # Hz, LCA_5

  cnt_angle_cmd = 0

  @classmethod
  def setUpClass(cls):
    if cls.__name__ != "TestVolvoSafetyBase":
      cls.DBC = combined_dbc(cls.PT_DBC)
    super().setUpClass()

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(get_safety_CP(self._CP()))

  def _CP(self):
    from opendbc.car.volvo.interface import CarInterface
    return CarInterface.get_non_essential_params(self.PLATFORM)

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, CarControllerParams)

  def _tx(self, msg):
    # An angle command is a pair: LCA (enable + authority envelope) then LCA_5 (angle).
    # Send both and pass only if safety allows both.
    if isinstance(msg, tuple):
      return all([self._tx(m) for m in msg])
    return super()._tx(msg)

  def _lca_msg(self, enabled: bool, authority_pos: int | None = None, authority_neg: int | None = None):
    values = {
      "LCA_ENABLE_INV": 0 if enabled else 1,
      "LCA_STEER_LOOSELY": (614 if enabled else 0) if authority_pos is None else authority_pos,
      "LCA_STEER_LOOSELY_INV": (-614 if enabled else 0) if authority_neg is None else authority_neg,
    }
    return self.packer.make_can_msg_safety("LCA", 2, values)

  def _lca_5_msg(self, angle: float, increment_timer: bool = True):
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("LCA_5", 2, {"LCA_5_STEER": angle})

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    return self._lca_msg(enabled), self._lca_5_msg(angle, increment_timer)

  def _angle_meas_msg(self, angle: float):
    return self.packer.make_can_msg_safety("PSCM", 2, {"PSCM_ANGLE_SENSOR": angle})

  def _speed_msg(self, speed):
    return self.packer.make_can_msg_safety("SPEED", 0, {"SPEED": round(speed / VOLVO_SPEED_TO_MS)})

  def _user_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("LCA_2", 0, {"BRAKE_PEDAL_PRESSED_B": int(brake)})

  @staticmethod
  def _fudged_speed(speed):
    # the speed safety limits with: what it reads from SPEED (sent as speed + 1), less its 1 m/s fudge
    return max(round((max(speed, 1) + 1) / VOLVO_SPEED_TO_MS) * VOLVO_SPEED_TO_MS - 1, 1)

  # ***** Volvo-specific steering tests *****

  def test_angle_cmd_when_enabled(self):
    # Lateral accel and jerk are tested against the vehicle model below
    pass

  def test_angle_cmd_when_disabled(self):
    # Not steering: LCA_5 is unchecked (the PSCM ignores it and openpilot relays the stock value),
    # but steering cannot be enabled while controls are not allowed
    for controls_allowed in (True, False):
      for steer_control_enabled in (True, False):
        for angle_meas in range(-90, 91, 30):
          self._reset_angle_measurement(angle_meas)
          for angle_cmd in (*range(-90, 91, 30), LCA_5_STOCK_INACTIVE):
            self.safety.set_controls_allowed(controls_allowed)
            self._set_prev_desired_angle(angle_cmd if abs(angle_cmd) <= self.STEER_ANGLE_MAX else angle_meas)
            # enabled, the angle is checked: the stock inactive value is past the PSCM limit
            should_tx = (controls_allowed and abs(angle_cmd) <= self.STEER_ANGLE_MAX) if steer_control_enabled else True
            self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(angle_cmd, steer_control_enabled)),
                             (controls_allowed, steer_control_enabled, angle_meas, angle_cmd))

  def test_inactive_resets_to_measured(self):
    # After an inactive LCA_5, the first active command is rate limited from the measured angle
    self._reset_speed_measurement(10)  # max ~85 deg, ~1.7 deg per LCA_5
    self._reset_angle_measurement(20)
    self.safety.set_controls_allowed(True)
    self._set_prev_desired_angle(-50)
    self.assertTrue(self._tx(self._angle_cmd_msg(LCA_5_STOCK_INACTIVE, False)))
    self.assertTrue(self._tx(self._angle_cmd_msg(20, True)))
    self._reset_angle_measurement(-20)
    self.assertTrue(self._tx(self._angle_cmd_msg(LCA_5_STOCK_INACTIVE, False)))
    self.assertFalse(self._tx(self._angle_cmd_msg(20, True)))

  def test_lca_enable_needs_controls_allowed(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._lca_msg(False)))
      self.assertEqual(controls_allowed, self._tx(self._lca_msg(True)))
      # any torque authority counts as steering, even with the enable bit off
      self.assertEqual(controls_allowed, self._tx(self._lca_msg(False, authority_pos=100, authority_neg=0)))
      self.assertEqual(controls_allowed, self._tx(self._lca_msg(False, authority_pos=0, authority_neg=-100)))

  def test_lca_authority_limit(self):
    self.safety.set_controls_allowed(True)
    for authority in range(-1024, 1024, 2):
      should_tx = abs(authority) <= 614
      self.assertEqual(should_tx, self._tx(self._lca_msg(True, authority_pos=authority)), authority)
      self.assertEqual(should_tx, self._tx(self._lca_msg(True, authority_neg=authority)), authority)

  def test_blocked_lca_keeps_angle_checks(self):
    # A blocked LCA never reaches the PSCM, which keeps steering from the last LCA it got, so
    # angles stay checked until a disabled LCA is sent
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(30)
    self._reset_angle_measurement(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
    self.assertFalse(self._tx(self._lca_msg(True, authority_pos=1000)))
    self.assertFalse(self._tx(self._lca_5_msg(LCA_5_STOCK_INACTIVE)))
    self.assertTrue(self._tx(self._lca_msg(False)))
    self.assertTrue(self._tx(self._lca_5_msg(LCA_5_STOCK_INACTIVE)))

  def test_controls_lost_while_steering(self):
    # openpilot sees the disengagement a few frames after safety: those angles are blocked too
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(10)
    self._reset_angle_measurement(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
    self.safety.set_controls_allowed(False)
    for _ in range(3):
      self.assertFalse(self._tx(self._lca_msg(True)))
      self.assertFalse(self._tx(self._lca_5_msg(0)))
    self.assertTrue(self._tx(self._angle_cmd_msg(LCA_5_STOCK_INACTIVE, False)))

  def test_max_angle(self):
    # At low speed the lateral accel limit is above the PSCM limit, which then applies
    self._reset_speed_measurement(1)
    for sign in (-1, 1):
      self.safety.set_controls_allowed(True)
      self._set_prev_desired_angle(sign * self.STEER_ANGLE_MAX)
      self.assertTrue(self._tx(self._angle_cmd_msg(sign * self.STEER_ANGLE_MAX, True)))
      self.assertFalse(self._tx(self._angle_cmd_msg(sign * (self.STEER_ANGLE_MAX + 1), True)))

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._fudged_speed(speed)
      vm_max_angle = get_max_angle_vm(speed, self.VM, CarControllerParams)
      if abs(vm_max_angle / self.STEER_ANGLE_MAX - 1) < 2 * LIMIT_MARGIN:
        continue  # ambiguous where the lateral accel limit meets the PSCM limit
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        # at limit (safety tolerance adds 1)
        max_angle = round_angle(vm_max_angle * (1 - LIMIT_MARGIN) * sign)
        max_angle = np.clip(max_angle, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self._set_prev_desired_angle(max_angle)
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)), (speed, sign))

        # above limit
        max_angle_raw = round_angle(vm_max_angle * (1 + LIMIT_MARGIN) * sign, 2 * sign)
        max_angle = np.clip(max_angle_raw, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self._set_prev_desired_angle(max_angle)
        # at low speeds max angle is above the PSCM limit, so going over has no effect
        should_tx = abs(max_angle_raw) >= self.STEER_ANGLE_MAX
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(max_angle, True)), (speed, sign))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = self._fudged_speed(speed)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._reset_angle_measurement(0)
        self._set_prev_desired_angle(0)
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # per LCA_5 message: two 100 Hz controller frames
        max_angle_delta = get_max_angle_delta_vm(speed, self.VM, CarControllerParams) * 2
        if max_angle_delta > self.STEER_ANGLE_MAX:
          continue  # limited by max angle instead

        # Stay within limits: up, hold, down
        at_limit = round_angle(max_angle_delta * (1 - LIMIT_MARGIN) * sign)
        self.assertTrue(self._tx(self._angle_cmd_msg(at_limit, True)), (speed, sign))
        self.assertTrue(self._tx(self._angle_cmd_msg(at_limit, True)), (speed, sign))
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)), (speed, sign))

        # Inject too high rates: up
        over_limit = round_angle(max_angle_delta * (1 + LIMIT_MARGIN) * sign, 2 * sign)
        self.assertFalse(self._tx(self._angle_cmd_msg(over_limit, True)), (speed, sign))

        # down
        self._set_prev_desired_angle(over_limit)
        self.assertTrue(self._tx(self._angle_cmd_msg(over_limit, True)), (speed, sign))
        self.assertFalse(self._tx(self._angle_cmd_msg(0, True)), (speed, sign))

        # recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)), (speed, sign))

  def test_car_limits_within_safety(self):
    # The car's limits (100 Hz, two frames per LCA_5) must never exceed safety
    from opendbc.car.lateral import apply_steer_angle_limits_vm
    for speed in (1., 3., 5., 10., 20., 30., 40.):
      self._reset_speed_measurement(speed)
      self._reset_angle_measurement(0)
      self.safety.set_controls_allowed(True)
      self._set_prev_desired_angle(0)
      apply_angle = 0.
      for target in (self.STEER_ANGLE_MAX, -self.STEER_ANGLE_MAX):
        for frame in range(200):
          # the car limits with its own speed, which safety reads 1 m/s lower
          apply_angle = apply_steer_angle_limits_vm(target, apply_angle, speed, 0., True, CarControllerParams, self.VM)
          if frame % 2 == 1:
            self.assertTrue(self._tx(self._angle_cmd_msg(apply_angle, True)), (speed, target, frame, apply_angle))


class TestVolvoSPASafety(TestVolvoSafetyBase):
  SAFETY_PARAM = 1  # VOLVO_FLAG_SPA
  PT_DBC = "volvo_front_1_spa"
  PLATFORM = CAR.POLESTAR_2
  GAS_PRESSED_THRESHOLD = 1.0  # %

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("ECM_1", 1, {"ACCELERATOR_PEDAL_POS": gas})

  def _pcm_status_msg(self, enable):
    # DBC scale (-1, 1): physical 1 is raw 0, active low
    return self.packer.make_can_msg_safety("BUS1_CRUISE_CONTROL", 1, {"CRUISE_CONTROL_SPA_ENABLED": int(enable)})


class TestVolvoCMASafety(TestVolvoSafetyBase):
  SAFETY_PARAM = 0
  PT_DBC = "volvo_front_1_cma"
  PLATFORM = CAR.VOLVO_XC40_RECHARGE
  GAS_PRESSED_THRESHOLD = 21  # 20 idle + 1

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("ECM_1", 1, {"ACCELERATOR_PEDAL_POS": gas})

  def _pcm_status_msg(self, enable):
    return self.packer.make_can_msg_safety("BUS1_CRUISE_CONTROL", 1, {"CRUISE_CONTROL_ENABLED": int(enable)})


if __name__ == "__main__":
  unittest.main()
