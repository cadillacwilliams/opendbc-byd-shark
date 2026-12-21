import copy

from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.byd.values import CAR, DBC, CarControllerParams as CCP
from opendbc.car.interfaces import CarStateBase

GearShifter = structs.CarState.GearShifter

# PREVIOUS (timer on any ACC_ON_1 dropout, replaced by the CMD_REQ_ACTIVE_LOW + gas rule below):
# ACC_HOLD_FRAMES = 150
# NEW: after the gas pedal is released, keep "cruise enabled" for this many CarState updates (100 Hz): 1.5 s
GAS_GRACE_FRAMES = 150

# BYD gear enum from DRIVE_STATE.GEAR
GEAR_MAP = {
  1: GearShifter.park,
  2: GearShifter.reverse,
  3: GearShifter.neutral,
  4: GearShifter.drive,
}


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.lkas_hud = {}
    # PREVIOUS: self.acc_off_frames = ACC_HOLD_FRAMES + 1
    self.cruise_engaged = False
    self.frames_since_gas = GAS_GRACE_FRAMES + 1  # start with no gas grace active

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    if self.CP.carFingerprint == CAR.BYD_SEALION_7:
      ret.wheelSpeeds.fl = cp.vl["WHEEL_SPEEDS"]["FL"] * CV.KPH_TO_MS
      ret.wheelSpeeds.rl = cp.vl["WHEEL_SPEEDS"]["RL"] * CV.KPH_TO_MS
      ret.vEgoRaw = (ret.wheelSpeeds.rl + ret.wheelSpeeds.fl) / 2.0
      ret.standstill = ret.vEgoRaw < 0.01
      ret.vEgoCluster = ret.vEgo * 1.068 # FIXME: update dbc multiplier to get correct kph

    elif self.CP.carFingerprint == CAR.BYD_SHARK:
      ret.wheelSpeeds.fl = cp.vl["WHEEL_SPEEDS"]["FL"] * CV.KPH_TO_MS
      ret.wheelSpeeds.rl = cp.vl["WHEEL_SPEEDS"]["RL"] * CV.KPH_TO_MS
      ret.vEgoRaw = (ret.wheelSpeeds.rl + ret.wheelSpeeds.fl) / 2.0
      ret.standstill = ret.vEgoRaw < 0.01
      ret.vEgoCluster = ret.vEgo * 1.068 # TODO: update dbc multiplier to get correct kph

    else:
      # speed
      speed_kph = cp.vl["WHEELSPEED_CLEAN"]["WHEELSPEED_CLEAN"]
      ret.vEgoRaw = speed_kph * CV.KPH_TO_MS
      ret.standstill = speed_kph < 0.1
      ret.vEgoCluster = ret.vEgo

    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # steering wheel
    ret.steeringAngleDeg = cp.vl["STEER_MODULE_2"]["STEER_ANGLE_2"]
    ret.steeringTorque = cp.vl["STEERING_TORQUE"]["MAIN_TORQUE"]
    ret.steeringTorqueEps = cp.vl["STEER_MODULE_2"]["DRIVER_EPS_TORQUE"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorqueEps) > CCP.STEER_DRIVER_OVERRIDE, 5)
    ret.steeringDisengage = abs(ret.steeringTorqueEps) > CCP.STEER_DRIVER_DISENGAGE

    # gas / brake
    ret.gasPressed = cp.vl["PEDAL"]["GAS_PEDAL"] > 0
    ret.brakePressed = bool(cp.vl["DRIVE_STATE"]["BRAKE_PRESSED"])

    # gear
    ret.gearShifter = GEAR_MAP.get(int(cp.vl["DRIVE_STATE"]["GEAR"]), GearShifter.unknown)

    # blinkers
    ret.leftBlinker = bool(cp.vl["STALKS"]["LEFT_BLINKER"])
    ret.rightBlinker = bool(cp.vl["STALKS"]["RIGHT_BLINKER"])

    # blind spot monitor
    ret.leftBlindspot = cp.vl["BSD_RADAR"]["LEFT_APPROACH"] != 0
    ret.rightBlindspot = cp.vl["BSD_RADAR"]["RIGHT_APPROACH"] != 0

    # doors / belt
    ret.doorOpen = any((
      cp.vl["METER_CLUSTER"]["FRONT_LEFT_DOOR"],
      cp.vl["METER_CLUSTER"]["FRONT_RIGHT_DOOR"],
      cp.vl["METER_CLUSTER"]["BACK_LEFT_DOOR"],
      cp.vl["METER_CLUSTER"]["BACK_RIGHT_DOOR"],
    ))
    ret.seatbeltUnlatched = not bool(cp.vl["METER_CLUSTER"]["SEATBELT_DRIVER"])

    # cruise state: ACC_HUD_ADAS and ACC_CMD are on bus 0 on the Shark
    # ACC_STATE: 0=OFF, 2=ACC_ON (available), 3=ACC_ACTIVE (enabled), 5=FORCE_ACCEL, 7=ERROR
    ret.cruiseState.speed = cp.vl["ACC_HUD_ADAS"]["SET_SPEED"] * CV.KPH_TO_MS
    # ORIGINAL (ACC_STATE in ACC_HUD_ADAS is stuck at 7 on the Shark, so this never engaged):
    # acc_state = int(cp.vl["ACC_HUD_ADAS"]["ACC_STATE"])
    # ret.cruiseState.available = acc_state in (2, 3, 5)
    # ret.cruiseState.enabled = acc_state in (3, 5)
    # NEW: ACC_CMD.ACC_ON_1 (0x32E bit 9) is the real "ACC engaged" bit on the Shark
    ret.cruiseState.available = True
    # ORIGINAL (ACC_ON_1 drops to 0 for ~0.3-3 s around gas pedal presses, which disengaged openpilot):
    # ret.cruiseState.enabled = bool(cp.vl["ACC_CMD"]["ACC_ON_1"])
    # PREVIOUS: 1.5 s timer on every ACC_ON_1 dropout
    # acc_on = bool(cp.vl["ACC_CMD"]["ACC_ON_1"])
    # if acc_on:
    #   self.acc_off_frames = 0
    # elif ret.brakePressed:
    #   self.acc_off_frames = ACC_HOLD_FRAMES + 1  # brake = real cancel, no hold
    # else:
    #   self.acc_off_frames = min(self.acc_off_frames + 1, ACC_HOLD_FRAMES + 1)
    # ret.cruiseState.enabled = acc_on or self.acc_off_frames <= ACC_HOLD_FRAMES
    #
    # NEW (must match safety/modes/byd.h so panda controls_allowed stays in sync):
    # 1) cruise is on if ACC_ON_1 is set OR the ACC is still actively commanding (CMD_REQ_ACTIVE_LOW == 0).
    #    CMD_REQ_ACTIVE_LOW stays 0 while the car brakes for a car ahead (ACC_ON_1 drops then) and was never 0
    #    while cruise was really off (checked on ~100k samples over 2 routes).
    # 2) the car turns all ACC bits off while the driver presses the gas, so if we were engaged, stay engaged
    #    while the gas is pressed and for GAS_GRACE_FRAMES after release.
    # The brake pedal always cancels immediately.
    acc_on = bool(cp.vl["ACC_CMD"]["ACC_ON_1"])
    acc_cmd_active = not bool(cp.vl["ACC_CMD"]["CMD_REQ_ACTIVE_LOW"])
    self.frames_since_gas = 0 if ret.gasPressed else min(self.frames_since_gas + 1, GAS_GRACE_FRAMES + 1)
    if acc_on or acc_cmd_active:
      self.cruise_engaged = True
    elif ret.brakePressed:
      self.cruise_engaged = False
    elif ret.gasPressed or self.frames_since_gas <= GAS_GRACE_FRAMES:
      pass  # driver is overriding with the gas: keep the previous state
    else:
      self.cruise_engaged = False
    ret.cruiseState.enabled = self.cruise_engaged
    ret.cruiseState.standstill = bool(cp.vl["ACC_CMD"]["STANDSTILL_STATE"])

    # forward stock LKAS HUD (comes from the camera on bus 2)
    self.lkas_hud = copy.copy(cp_cam.vl["LKAS_HUD_ADAS"])

    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
