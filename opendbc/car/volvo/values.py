from dataclasses import dataclass, field

from opendbc.car.structs import CarParams
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimitsVM
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 1  # 100 Hz LCA command frequency (controlsd runs at 100 Hz)

  # Angle command limits. The angle is sent in LCA_5 at 50 Hz; it is rate limited every
  # 100 Hz frame, so two frames per LCA_5 match the panda's 50 Hz per-message limit.
  # Lateral accel/jerk use opendbc's ISO-based limits through the safety vehicle model
  # (get_safety_CP), which the panda mirrors in volvo.h (steer_angle_cmd_checks_vm).
  ANGLE_LIMITS: AngleSteeringLimitsVM = AngleSteeringLimitsVM(
    540,  # deg, STEER_ANGLE_MAX (1.5 turns to lock); must match VOLVO_MAX_ANGLE_CAN in volvo.h
    MAX_ANGLE_RATE=2.5,  # deg/10ms frame (250 deg/s): comfort cap where the jerk limit allows more (below ~25 km/h)
  )

  # Driver torque (DRIVER_INPUT.STEERING_DRIVER_INPUT, raw units) above which the driver
  # is steering. The car's own hands-on flag (PSCM.HANDS_ON_STEERING_WHEEL_A == 195) is
  # set ~81% of the time at |raw| 2-3 and ~95% from 4, while |raw| stays <= 2 for 99% of
  # hands-off engaged driving (route 00000073--218df1c998).
  # steeringPressed: driver torque with wheel-inertia torque removed (carstate.SteerTorqueInertiaComp),
  # above STEER_THRESHOLD, debounced over 5 frames. Raw torque reads 5-8 counts hands-off when the
  # PSCM snaps the wheel, which aborted lateral maneuvers; compensated, hands-off torque while
  # engaged stays within 5.1 and above 4 for at most 2 frames (routes 00000078, 00000079, 0000007a).
  STEER_THRESHOLD = 4
  STEER_INERTIA_K = 2.27e-3   # counts per deg/s^2 of wheel acceleration, fitted on hands-off maneuvers
  STEER_INERTIA_DELAY = 3     # frames the torque is delayed to line up with the acceleration estimate

  # Max absolute error between commanded and actual steering angle during a driver override,
  # as a function of speed. Bounds EPS fight torque: driver torque needed scales
  # ~linearly with |cmd - actual|. Not applied outside an override. A fixed 3 deg kept openpilot from winding the wheel
  # fast enough through low-speed junctions (it held the wheel to ~20 deg/s at 20 km/h
  # while the jerk limit allows ~430 deg/s), so the cap is wide at low speed and
  # tightens to stock Pilot Assist's observed ~3 deg gap at speed. The lateral jerk/accel
  # limits above are applied after it.
  # See docs/plans/2026-04-21-override-softening-investigation.md.
  MAX_ERR_DEG_BP = [0., 15 / 3.6, 30 / 3.6, 90 / 3.6]  # m/s
  MAX_ERR_DEG_V = [20., 15., 8., 3.]                     # deg

  # LCA torque-authority envelope, modeled after stock Pilot Assist behavior.
  # LCA_STEER_LOOSELY (positive arm) and LCA_STEER_LOOSELY_INV (negative arm)
  # form a directional envelope that PSCM applies to its EPS torque. Stock PA:
  #  - holds both arms at saturation (±LCA_AUTH_MAX) when no driver torque
  #  - on driver override, collapses both arms symmetrically at COLLAPSE_RATE
  #    until envelope reaches ~±LCA_AUTH_SPLIT, then splits asymmetrically:
  #    the arm matching driver direction (yielding) settles at ±PLATEAU_YIELD,
  #    the counter arm holds at ±PLATEAU_COUNTER (yield is shallower than counter)
  #  - rebuilds at REBUILD_RATE after release (~3 s back to saturation)
  # See route_analysis/lca_override_mechanism.md for the data behind these.
  # LCA_RATE_OF_CHANGE while steering: how fast the PSCM aims to reach the commanded angle (higher
  # is faster). Self-driven wheel rate measured hands-off: ~50 deg/s p90 (max ~60) at 80, ~80 deg/s
  # p90 (max ~85) at 200 (route 00000077). Stock PA sends 34, and 69-132 during an override; 251
  # is sent while inactive. The panda still bounds the commanded trajectory.
  LCA_RATE_ACTIVE = 200

  LCA_AUTH_MAX = 614              # signal saturation
  LCA_AUTH_PLATEAU_COUNTER = 130  # counter-arm magnitude during sustained override
  # Override trigger thresholds on |CS.out.steeringTorque| (op-convention raw
  # units, mirror of DRIVER_INPUT). Must be ABOVE the resting-hand noise floor
  # (CS.steeringPressed uses |raw|>2 as a sensitive DM-fallback floor and does
  # NOT indicate override intent — don't use it for envelope triggering).
  # Hysteresis: enter override at ENTER, exit at EXIT (< ENTER) to prevent the
  # envelope flapping between collapse and rebuild when driver torque hovers
  # near a single threshold (was causing ~10 Hz EPS-torque ripple in lane
  # changes when driver applied 6-8 raw to "ride along" with op).
  LCA_AUTH_OVERRIDE_ENTER = 5
  LCA_AUTH_OVERRIDE_EXIT = 3
  # Entry debounce, like Tesla's update_steering_pressed: above ENTER for ENTER_FRAMES (50 ms),
  # or at once above ENTER_IMMEDIATE.
  LCA_AUTH_OVERRIDE_ENTER_FRAMES = 5
  LCA_AUTH_OVERRIDE_ENTER_IMMEDIATE = 9
  # "Light contact" / haptic-acknowledgment region. When |drv| crosses into
  # [LIGHT_THRESH, OVERRIDE_THRESH] from below, briefly collapse the envelope
  # for LIGHT_HOLD_FRAMES (a haptic confirmation of hand-on-wheel detection),
  # then rebuild even while the contact persists. Prevents the driver from
  # needing to sustain force just to feel that the system noticed them — helps
  # with hand-fatigue / RSI.
  # Rising edge detected via per-frame derivative; the brief-yield window does
  # NOT re-arm while still active, so a steady elevated torque only triggers
  # one yield and then the envelope rebuilds.
  # Cooldown: light_collapse only fires when real_override has been off for
  # LIGHT_COOLDOWN_FRAMES — suppresses repeated firings during active
  # co-steering (lane changes), where |drv| oscillates and would otherwise
  # re-arm the haptic-ack window each time, causing felt ripple.
  LCA_AUTH_LIGHT_THRESH = 3            # min |drv| to consider as contact
  LCA_AUTH_LIGHT_RISE_DELTA = 1.0      # min per-frame increase in |drv| to count as rising contact
  LCA_AUTH_LIGHT_HOLD_FRAMES = 15      # ~150 ms of yield on fresh light contact
  LCA_AUTH_LIGHT_COOLDOWN_FRAMES = 30  # ~300 ms quiet-time on real_override before light contact re-arms
  # Yield-arm plateau scales with driver-torque magnitude so brief strong presses
  # (potholes, lane corrections) get full yield while light sustained pressure
  # only gets a soft yield. yield_signed = YIELD_BASE − YIELD_SLOPE *
  # max(0, drv_mag_filt − OVERRIDE_ENTER), clamped to [YIELD_MIN, YIELD_BASE].
  # At |drv|=7 (just over threshold): yield = +60 (light resistance).
  # At |drv|=14: yield ≈ -4 (crosses past zero — EPS hands wheel to driver).
  # drv_mag_filt is a low-pass of |drv| (alpha=0.04, ~250 ms time constant) —
  # without it, 1-2 unit driver-torque jitter became ~10 unit yield-arm jitter
  # which PSCM converted to felt ripple at sustained co-steering pressure.
  LCA_AUTH_YIELD_BASE = 60        # yield-arm magnitude at the override threshold
  LCA_AUTH_YIELD_SLOPE = 8        # counts of yield reduction per unit |drv torque| above threshold
  LCA_AUTH_YIELD_MIN = -30        # cap how far past zero the yield arm can go (full hand-over)
  LCA_AUTH_YIELD_LP_ALPHA = 0.04  # LP-filter coefficient on |drv| for yield calc (~250 ms tau)
  LCA_AUTH_SPLIT = 200            # symmetric → asymmetric handover
  LCA_AUTH_REBUILD_RATE = 230     # counts/s (≈ 2.7 s rebuild from 0 to 614)
  LCA_AUTH_COLLAPSE_RATE = 2500   # counts/s base (scales with |drv|/THRESH for sharper pothole jolts)


@dataclass
class VolvoCarDocs(CarDocs):
  package: str = "Pilot Assist & Adaptive Cruise Control"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class VolvoCMAPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.main: 'volvo_mid_1',
    Bus.party: 'volvo_mid_1',
    Bus.pt: 'volvo_front_1_cma',
  })

@dataclass
class VolvoSPAPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.main: 'volvo_mid_1',
    Bus.party: 'volvo_mid_1',
    Bus.pt: 'volvo_front_1_spa',
  })


class CAR(Platforms):
  VOLVO_XC40_RECHARGE = VolvoCMAPlatformConfig(
    [VolvoCarDocs("Volvo XC40 Recharge 2021-2023")],
    CarSpecs(
      wheelbase=2.702,
      steerRatio=15.8,
      centerToFrontRatio=0.52,
    ),
  )

  VOLVO_S60_RECHARGE = VolvoSPAPlatformConfig(
    [VolvoCarDocs("Volvo S60 Recharge 2024")],
    CarSpecs(
      wheelbase=2.872,
      steerRatio=16.2,
      centerToFrontRatio=0.516,
    ),
  )

  # Polestar 2 is technically CMA, but appears to use SPA DBC for CAN 1 bus
  POLESTAR_2 = VolvoSPAPlatformConfig(
    [VolvoCarDocs("Polestar 2 2020+")],
    CarSpecs(
      wheelbase=2.735,
      steerRatio=15.8,
      centerToFrontRatio=0.52,
    ),
  )

# FW Query configuration for Volvo CMA platform
# FW_QUERY_CONFIG = FwQueryConfig(
#   requests=[
#     Request(
#       [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.UDS_VERSION_REQUEST],
#       [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.UDS_VERSION_RESPONSE],
#       bus=0,
#     ),
#   ],
# )
FW_QUERY_CONFIG = FwQueryConfig(
  requests=[],
  fw_version_regex=b"",
)

DBC = CAR.create_dbc_map()
