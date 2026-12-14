from opendbc.car import structs, get_safety_config
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.volvo.carcontroller import CarController
from opendbc.car.volvo.carstate import CarState
from opendbc.car.volvo.values import VolvoSPAPlatformConfig, CAR

TransmissionType = structs.CarParams.TransmissionType

VOLVO_FLAG_SPA = 1


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = 'volvo'

    safety_param = 0
    if isinstance(CAR(candidate).config, VolvoSPAPlatformConfig):
      safety_param = VOLVO_FLAG_SPA
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.volvo, safety_param)]
    #ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]

    ret.dashcamOnly = False

    # Fallback until lagd learns the delay, which it only does above 50 mph. Measured command-to-
    # wheel lag is 0.2-0.25 s at 35-70 km/h but 0.45-1.5 s in low-speed turns, where the PSCM's
    # self-driven rate cap (~30-85 deg/s depending on LCA_RATE_OF_CHANGE) adds lag; 0.45 (0.65 s
    # with lagd's +0.2) has openpilot ask for turns earlier as a compromise.
    ret.steerActuatorDelay = 0.45
    # Seconds the angle error must exceed 2.5 deg before openpilot flags saturation (openpilot default 1.0).
    # At 0.1 the ~180 ms PSCM lag alone tripped "Turn Exceeds Steering Limit" at sine peaks (route 0000007b).
    ret.steerLimitTimer = 1.0
    ret.steerAtStandstill = True

    # Use angle-based steering control for Volvo CMA platform
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    # Note: No lateral tuning configuration needed for basic angle control
    ret.radarUnavailable = True

    ret.alphaLongitudinalAvailable = False

    ret.pcmCruise = True

    return ret