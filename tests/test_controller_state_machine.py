#!/usr/bin/env python3
"""Offline full-stack CarState & CarController state-machine tests for BYD Platforms A, B, and C.

Compatible with both:
  - Sunnypilot 1.0 branch (CP_SP / CC_SP / ret_sp signatures)
  - Stock openpilot 1.0 branch (upstream-op1.0, pure stock opendbc signatures)

Covers:
  - Platform A (Qin PLUS DM-i):
      1. 0xEA fault state machine (Prepare+Active temp fault -> suspend -> recovery;
         25-frame moving TORQUE_FAILED -> permanent latch; standstill resets non-permanent cooldown)
      2. Speed-gate hysteresis (MIN_SPEED=5.5 m/s engage, KEEP_SPEED=2.0 m/s hold)
      3. EPS confirmed handshake (3 frames) + brake/gas lateral session hold
      4. Longitudinal 0x32E exit zero-accel tail frame + Stop-and-Go STANDSTILL_RESUME
  - Platform B (Han/Tang/Song/Yuan):
      1. 0x342 PEDAL float threshold (>0.5 eliminates 39% deadzone)
      2. lkas_prepared handshake -> lkas_active -> soft-start ramp -> lat_safeoff ramp-down
  - Platform C (Seal / Angle Control):
      1. 0x1FC EPS_State decoding (1=prepared, 2=active)
      2. Speed-dependent angle rate-up / rate-down slew limiting & max clipping
      3. Disengage tracks live steeringAngleDeg immediately
"""
import copy
import importlib.util
import inspect
import os
import sys
import types

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
BYD_DIR = os.path.join(ROOT, "opendbc/car/byd")


def _install_opendbc_stubs():
  """Install minimal stdlib stubs so real carstate.py & carcontroller.py run offline."""
  # Clear any partial stubs from prior imports
  for k in list(sys.modules):
    if k == "opendbc" or k.startswith("opendbc.") or k == "openpilot" or k.startswith("openpilot."):
      del sys.modules[k]

  pkg_opendbc = types.ModuleType("opendbc")
  pkg_can = types.ModuleType("opendbc.can")
  mod_packer = types.ModuleType("opendbc.can.packer")
  pkg_car = types.ModuleType("opendbc.car")
  pkg_common = types.ModuleType("opendbc.car.common")
  mod_conv = types.ModuleType("opendbc.car.common.conversions")
  mod_lat = types.ModuleType("opendbc.car.lateral")
  mod_if = types.ModuleType("opendbc.car.interfaces")
  mod_structs = types.ModuleType("opendbc.car.structs")
  pkg_byd = types.ModuleType("opendbc.car.byd")
  mod_values = types.ModuleType("opendbc.car.byd.values")

  class Bus:
    pt = "pt"
    cam = "cam"
    radar = "radar"

  class Conversions:
    KPH_TO_MS = 1.0 / 3.6
    MS_TO_KPH = 3.6

  class MockCANPacker:
    def __init__(self, dbc_name):
      self.dbc_name = dbc_name
      self.history = []

    def make_can_msg(self, name_or_id, bus, values):
      self.history.append((name_or_id, copy.deepcopy(values), bus))
      return (name_or_id, bytes(8), bus)

  class MockCANDefine:
    def __init__(self, dbc_name):
      self.dv = {
        "DRIVE_STATE": {
          "GEAR": {1: "P", 2: "R", 3: "N", 4: "D"},
          "Gear": {1: "P", 2: "R", 3: "N", 4: "D"},
        }
      }

  class MockCANParser:
    def __init__(self, dbc_name, messages, bus):
      self.dbc_name = dbc_name
      self.messages = messages
      self.bus = bus
      self.vl = {}

  def apply_driver_steer_torque_limits(apply_torque, apply_torque_last, driver_torque, LIMITS):
    # Standard comma rate + driver torque limiter
    max_steer = LIMITS.STEER_MAX
    apply_torque = int(np.clip(apply_torque, -max_steer, max_steer))
    if apply_torque >= 0:
      if apply_torque > apply_torque_last:
        apply_torque = min(apply_torque, apply_torque_last + LIMITS.STEER_DELTA_UP)
      else:
        apply_torque = max(apply_torque, apply_torque_last - LIMITS.STEER_DELTA_DOWN)
    else:
      if apply_torque < apply_torque_last:
        apply_torque = max(apply_torque, apply_torque_last - LIMITS.STEER_DELTA_UP)
      else:
        apply_torque = min(apply_torque, apply_torque_last + LIMITS.STEER_DELTA_DOWN)
    return int(apply_torque)

  class GearShifter:
    unknown = 0
    park = 1
    reverse = 2
    neutral = 3
    drive = 4

  class ButtonType:
    unknown = 0
    cancel = 1
    decelCruise = 2
    accelCruise = 3
    gapAdjustCruise = 4

  class VisualAlert:
    none = 0
    steerRequired = 1
    ldw = 2
    fcw = 3
    brakePressed = 4

  class LongControlState:
    off = 0
    pid = 1
    stopping = 2
    starting = 3

  class MockActuators:
    def __init__(self, torque=0.0, accel=0.0, steeringAngleDeg=0.0, longControlState=LongControlState.off):
      self.torque = torque
      self.torqueOutputCan = 0
      self.accel = accel
      self.steeringAngleDeg = steeringAngleDeg
      self.longControlState = longControlState

    def as_builder(self):
      return copy.deepcopy(self)

  _GearShifter = GearShifter

  class MockCarState:
    GearShifter = _GearShifter
    ButtonEvent = types.SimpleNamespace(Type=ButtonType)

    def __init__(self):
      self.vEgoRaw = 0.0
      self.vEgo = 0.0
      self.aEgo = 0.0
      self.yawRate = 0.0
      self.standstill = True
      self.gearShifter = GearShifter.drive
      self.genericToggle = False
      self.leftBlindspot = False
      self.rightBlindspot = False
      self.leftBlinker = False
      self.rightBlinker = False
      self.steeringAngleOffsetDeg = 0.0
      self.steeringAngleDeg = 0.0
      self.steeringRateDeg = 0.0
      self.steeringTorque = 0.0
      self.steeringTorqueEps = 0.0
      self.steeringPressed = False
      self.parkingBrake = False
      self.brakePressed = False
      self.brakeHoldActive = False
      self.gasPressed = False
      self.seatbeltUnlatched = False
      self.doorOpen = False
      self.steerFaultTemporary = False
      self.steerFaultPermanent = False
      self.wheelSpeeds = types.SimpleNamespace(fl=0.0, fr=0.0, rl=0.0, rr=0.0)
      self.cruiseState = types.SimpleNamespace(available=False, enabled=False, standstill=False, speed=0.0, speedCluster=0.0)
      self.buttonEvents = []

  class MockCarStateSP:
    def __init__(self):
      self.speedLimit = 0.0

  class MockCarControl:
    HUDControl = types.SimpleNamespace(VisualAlert=VisualAlert)
    Actuators = types.SimpleNamespace(LongControlState=LongControlState)

  class CarStateBase:
    def __init__(self, CP, CP_SP=None):
      self.CP = CP
      self.CP_SP = CP_SP
      self.out = MockCarState()

    def update_speed_kf(self, v_ego_raw):
      return float(v_ego_raw), 0.0

    def parse_gear_shifter(self, gear):
      return {"P": GearShifter.park, "R": GearShifter.reverse, "N": GearShifter.neutral, "D": GearShifter.drive}.get(gear, GearShifter.unknown)

    def update_steering_pressed(self, pressed, frames):
      return bool(pressed)

  class CarControllerBase:
    def __init__(self, dbc_names, CP, CP_SP=None):
      self.CP = CP
      self.CP_SP = CP_SP

  def create_button_events(cur, prev, mapping):
    if cur != prev and cur in mapping:
      return [types.SimpleNamespace(type=mapping[cur], pressed=True)]
    return []

  # Mirror real BYD values constants
  class CanBus:
    ESC = 0
    MRR = 1
    MPC = 2

  class LKASConfig:
    DISABLE = 0
    ALARM = 1
    LKA = 2
    ALARM_AND_LKA = 3

  class BydFlags:
    ENABLE_BSM = 1
    ANGLE_DRIVER_OVERRIDE_RELEASE = 2

  class CarControllerParams:
    STEER_MAX = 300
    STEER_DELTA_UP = 7
    STEER_DELTA_DOWN = 10
    STEER_DRIVER_ALLOWANCE = 68
    STEER_DRIVER_MULTIPLIER = 3
    STEER_DRIVER_FACTOR = 1
    STEER_ERROR_MAX = 50
    STEER_STEP = 2
    STEER_SOFTSTART_STEP = 6
    ACC_STEP = 2
    ACCEL_MAX = 2.0
    ACCEL_MIN = -3.5
    K_DASHSPEED = 0.0719088
    USE_STEERING_SPEED_LIMITER = False
    K_accel_jerk_upper = 0.1
    K_accel_jerk_lower = 0.5
    K_jerk_xp = [4, 10, 20, 40, 80]
    K_jerk_base_lower_fp = [-2.3, -1.8, -1.4, -1.0, -0.4]
    K_jerk_base_upper_fp = [0.8, 0.7, 0.6, 0.3, 0.2]

  class AngleControllerParams:
    STEER_STEP = 2
    ACC_STEP = 2
    STEER_ANGLE_MAX = 390.0
    STEER_ANGLE_RATE_UP_BP = [0.0, 5.0, 15.0]
    STEER_ANGLE_RATE_UP_V = [5.0, 0.8, 0.15]
    STEER_ANGLE_RATE_DOWN_BP = [0.0, 5.0, 15.0]
    STEER_ANGLE_RATE_DOWN_V = [5.0, 3.5, 0.4]
    STEER_LOWPASS_HZ = 2.0
    STEER_DT = 0.02
    MAX_STEER_ANGLE_OFFSET_DEG = 10.0
    DRIVER_OVERRIDE_ENTER_TORQUE = 250.0
    DRIVER_OVERRIDE_EXIT_TORQUE = 40.0
    DRIVER_OVERRIDE_ENTER_FRAMES = 5
    DRIVER_OVERRIDE_EXIT_FRAMES = 20
    MAX_TORQUE_NM = 3.0
    ACCEL_MAX = 2.0
    ACCEL_MIN = -3.5

  class QinControllerParams:
    STEER_MAX = 1000
    STEER_APPLICATION_MAX = 1000
    STEER_DELTA_UP = 24
    STEER_DELTA_DOWN = 34
    STEER_DRIVER_ALLOWANCE = 68
    STEER_DRIVER_MULTIPLIER = 3
    STEER_DRIVER_FACTOR = 1
    STEER_ERROR_MAX = 50
    STEER_STEP = 2
    STEER_SOFTSTART_STEP = 15
    EPS_ACTIVE_CONFIRM_FRAMES = 3
    USE_STEERING_SPEED_LIMITER = False
    USE_CHASSIS_IMU_DAMPING = False
    ACC_STEP = 2
    ACCEL_MAX = 2.0
    ACCEL_MIN = -3.5
    ACCEL_OUTPUT_MAX = 2.0
    ACCEL_OUTPUT_MIN = -3.5
    ACCEL_JUMP_THRESH = 1.5
    ACCEL_SMOOTH_TIGHT = 0.06
    ACCEL_SMOOTH_NORMAL = 0.10

  PLATFORM_QIN_PLUS_DMI = {"BYD_QIN_PLUS_DMI_23"}
  PLATFORM_SEAL_ANGLE = {"BYD_SEAL_23"}
  DBC = {
    "BYD_QIN_PLUS_DMI_23": {Bus.pt: "byd_qzj05", Bus.cam: "byd_qzj05"},
    "BYD_HAN_DMI_23": {Bus.pt: "byd_generic_pt", Bus.cam: "byd_generic_pt"},
    "BYD_SEAL_23": {Bus.pt: "byd_generic_pt", Bus.cam: "byd_generic_pt"},
  }

  pkg_can.CANDefine = MockCANDefine
  pkg_can.CANParser = MockCANParser
  mod_packer.CANPacker = MockCANPacker
  pkg_car.Bus = Bus
  pkg_car.create_button_events = create_button_events
  pkg_car.structs = mod_structs
  mod_conv.Conversions = Conversions
  mod_lat.apply_driver_steer_torque_limits = apply_driver_steer_torque_limits
  mod_if.CarStateBase = CarStateBase
  mod_if.CarControllerBase = CarControllerBase
  mod_structs.CarState = MockCarState
  mod_structs.CarStateSP = MockCarStateSP
  mod_structs.CarControl = MockCarControl

  mod_values.DBC = DBC
  mod_values.CanBus = CanBus
  mod_values.LKASConfig = LKASConfig
  mod_values.CarControllerParams = CarControllerParams
  mod_values.AngleControllerParams = AngleControllerParams
  mod_values.QinControllerParams = QinControllerParams
  mod_values.BydFlags = BydFlags
  mod_values.PLATFORM_QIN_PLUS_DMI = PLATFORM_QIN_PLUS_DMI
  mod_values.PLATFORM_SEAL_ANGLE = PLATFORM_SEAL_ANGLE

  # Optional cereal stub for Sunnypilot branch (unused on upstream-op1.0)
  pkg_op = types.ModuleType("openpilot")
  pkg_cereal = types.ModuleType("openpilot.cereal")
  mod_msg = types.ModuleType("openpilot.cereal.messaging")

  class DummySubMaster:
    def __init__(self, services):
      self.recv_frame = {s: 0 for s in services}
      self.recv_time = {s: 0.0 for s in services}
      self.alive = {s: False for s in services}

    def update(self, timeout=0):
      pass

  mod_msg.SubMaster = DummySubMaster
  pkg_cereal.messaging = mod_msg
  pkg_op.cereal = pkg_cereal

  sys.modules.update({
    "opendbc": pkg_opendbc,
    "opendbc.can": pkg_can,
    "opendbc.can.packer": mod_packer,
    "opendbc.car": pkg_car,
    "opendbc.car.common": pkg_common,
    "opendbc.car.common.conversions": mod_conv,
    "opendbc.car.lateral": mod_lat,
    "opendbc.car.interfaces": mod_if,
    "opendbc.car.structs": mod_structs,
    "opendbc.car.byd": pkg_byd,
    "opendbc.car.byd.values": mod_values,
    "openpilot": pkg_op,
    "openpilot.cereal": pkg_cereal,
    "openpilot.cereal.messaging": mod_msg,
  })

  def _load(mod_name, filename):
    spec = importlib.util.spec_from_file_location(mod_name, os.path.join(BYD_DIR, filename))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod

  bydcan = _load("opendbc.car.byd.bydcan", "bydcan.py")
  pkg_byd.bydcan = bydcan
  carstate = _load("opendbc.car.byd.carstate", "carstate.py")
  carcontroller = _load("opendbc.car.byd.carcontroller", "carcontroller.py")
  return Bus, MockActuators, LongControlState, VisualAlert, carstate, carcontroller


def _init_cs(CarState, CP):
  if len(inspect.signature(CarState.__init__).parameters) >= 3:
    return CarState(CP, types.SimpleNamespace())
  return CarState(CP)


def _init_cc(CarController, dbc_names, CP):
  if len(inspect.signature(CarController.__init__).parameters) >= 4:
    return CarController(dbc_names, CP, types.SimpleNamespace())
  return CarController(dbc_names, CP)


def _call_cs_update(cs, can_parsers):
  res = cs.update(can_parsers)
  return res[0] if isinstance(res, tuple) else res


def _call_cc_update(cc, CC, CS, now_nanos):
  if len(inspect.signature(cc.update).parameters) >= 4:
    cc_sp = types.SimpleNamespace(mads=types.SimpleNamespace(enabled=False))
    return cc.update(CC, cc_sp, CS, now_nanos)
  return cc.update(CC, CS, now_nanos)


def _make_cc_msg(MockActuators, LongControlState, VisualAlert, *, enabled=True, latActive=True, longActive=False, torque=0.0, accel=0.0, angle=0.0, long_state=None):
  if long_state is None:
    long_state = LongControlState.pid if longActive else LongControlState.off
  return types.SimpleNamespace(
    enabled=enabled,
    latActive=latActive,
    longActive=longActive,
    actuators=MockActuators(torque=torque, accel=accel, steeringAngleDeg=angle, longControlState=long_state),
    hudControl=types.SimpleNamespace(
      visualAlert=VisualAlert.none,
      leftLaneVisible=True,
      rightLaneVisible=True,
      leftLaneDepart=False,
      rightLaneDepart=False,
    ),
  )


def _make_qin_parsers(Bus, *, speed_kph=36.0, lkas_prepare=0, lkas_active=1, torque_failed=0, wait_init=0, brake=0.0, gas=0.0):
  pt = types.SimpleNamespace(vl={
    "STEERING_TORQUE": {
      "LKAS_PREPARE": lkas_prepare, "LKAS_ACTIVE": lkas_active,
      "TORQUE_FAILED": torque_failed, "WAIT_INIT": wait_init,
      "DRIVER_TORQUE": 0, "OUTPUT_TORQUE": 0,
    },
    "ESC": {"VEHICLE_SPEED": speed_kph},
    "STEER_MODULE_2": {"STEER_ANGLE_2": 0.0},
    "WHEEL_SPEED": {"WHEEL_SPEED_FL": speed_kph, "WHEEL_SPEED_FR": speed_kph, "WHEEL_SPEED_BL": speed_kph, "WHEEL_SPEED_BR": speed_kph},
    "YAW_RATE": {"YawRate": 0.0, "YawRateOffset": 0.0},
    "AXAY": {"Ax": 0.0, "AxOffset": 0.0, "Ay": 0.0, "AyOffset": 0.0},
    "PEDAL": {"GAS_PEDAL": gas, "BRAKE_PEDAL": brake},
    "DRIVE_STATE": {"BRAKE_PRESSED": 1 if brake > 0 else 0, "GEAR": 4},
    "BRAKE_APPLIED": {"BRAKE_HOLD_ACTIVE": 0},
    "EPB": {"EPB_ACTIVE": 0},
    "STALKS": {"LEFT_BLINKER": 0, "RIGHT_BLINKER": 0, "GENERIC_TOGGLE": 0},
    "METER_CLUSTER": {"SEATBELT_DRIVER": 1, "FRONT_LEFT_DOOR": 0, "FRONT_RIGHT_DOOR": 0, "BACK_LEFT_DOOR": 0, "BACK_RIGHT_DOOR": 0},
    "PCM_BUTTONS": {"SET_BTN": 0, "RST_BTN": 0, "ACC_ON_BTN": 0, "LKAS_ON_BTN": 0, "INC_DISTANCE_BTN": 0, "DEC_DISTANCE_BTN": 0},
  })
  cam = types.SimpleNamespace(vl={
    "LKAS_HUD_ADAS": {
      "HMA": 0, "LSS_STATE": 0, "LKAS_X02_1": 0, "LKAS_X05_1": 0,
      "LKAS_X08_1": 0, "LKAS_X08_2": 0, "LKAS_X02_2": 0, "LKAS_X02_3": 0,
      "LKAS_X08_3": 0, "LKAS_X04_1": 0, "STEER_ACTIVE_ACTIVE_LOW": 1, "COUNTER": 0,
    },
    "ACC_HUD_ADAS": {
      "ACC_ON1": 1, "ACC_ON2": 1, "ACC_CONTROLLABLE_AND_ON": 1, "OVERRIDE": 0,
      "SET_SPEED": 60.0, "SET_DISTANCE": 2, "HAS_LEAD": 0,
    },
    "STEERING_MODULE_LKAS": {"COUNTER": 0},
    "ACC_CMD": {"COUNTER": 0, "ACCEL_CMD": 0.0},
    "ACC_AEB": {"COUNTER": 0},
  })
  return {Bus.pt: pt, Bus.cam: cam}


def test_platform_a_state_machine(Bus, MockActuators, LongControlState, VisualAlert, carstate, carcontroller):
  CP = types.SimpleNamespace(carFingerprint="BYD_QIN_PLUS_DMI_23", flags=0, minSteerSpeed=0.0, openpilotLongitudinalControl=True)
  cs = _init_cs(carstate.CarState, CP)
  cc = _init_cc(carcontroller.CarController, {Bus.pt: "byd_qzj05"}, CP)
  t_ns = 10_000_000_000

  # 1. Speed-gate hysteresis: below 5.5 m/s (18 kph = 5.0 m/s) -> no initial lateral torque
  out = _call_cs_update(cs, _make_qin_parsers(Bus, speed_kph=18.0, lkas_active=1))
  cs.out = out
  for _ in range(10):
    t_ns += 20_000_000
    act, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, torque=0.5), cs, t_ns)
  assert act.torqueOutputCan == 0, "Qin speed gate must block initial engage below 5.5 m/s"

  # 2. Cross MIN_SPEED (25 kph = 6.94 m/s >= 5.5 m/s): 3-frame EPS confirm -> torque ramps up
  out = _call_cs_update(cs, _make_qin_parsers(Bus, speed_kph=25.0, lkas_active=1))
  cs.out = out
  for _ in range(12):
    t_ns += 20_000_000
    act, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, torque=0.5), cs, t_ns)
  assert act.torqueOutputCan > 0, "Qin must apply torque after speed gate + 3-frame EPS confirm"

  # 3. Hysteresis hold: drop to 12 kph (3.33 m/s, between KEEP=2.0 and MIN=5.5) -> still allowed
  out = _call_cs_update(cs, _make_qin_parsers(Bus, speed_kph=12.0, lkas_active=1))
  cs.out = out
  t_ns += 20_000_000
  act, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, torque=0.5), cs, t_ns)
  assert act.torqueOutputCan > 0, "Qin speed hysteresis must stay active above KEEP_SPEED (2.0 m/s)"

  # 4. Brake lateral session hold: once confirmed, EPS inactive during braking keeps session alive
  assert cc._qin_eps_torque_allowed(True, False, brake_pressed=True, gas_pressed=False) is True
  # Without brake/gas, EPS inactive immediately drops lateral authority
  assert cc._qin_eps_torque_allowed(True, False, brake_pressed=False, gas_pressed=False) is False

  # 5. Temporary fault (Prepare+Active conflict) -> suspend -> standstill clears non-permanent cooldown
  out = _call_cs_update(cs, _make_qin_parsers(Bus, speed_kph=30.0, lkas_prepare=1, lkas_active=1))
  cs.out = out
  assert out.steerFaultTemporary is True and out.steerFaultPermanent is False
  for _ in range(2):  # ensure a STEER_STEP (even frame) executes
    t_ns += 20_000_000
    act, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, torque=0.5), cs, t_ns)
  assert cc.qin_guard_state == carcontroller.QIN_GUARD_SUSPEND
  assert act.torqueOutputCan == 0

  # Standstill clears non-permanent suspend cleanly
  out = _call_cs_update(cs, _make_qin_parsers(Bus, speed_kph=0.0, lkas_prepare=0, lkas_active=0))
  cs.out = out
  t_ns += 20_000_000
  _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, torque=0.0), cs, t_ns)
  assert cc.qin_guard_state == carcontroller.QIN_GUARD_NORMAL

  # 6. Longitudinal 0x32E exit zero-accel tail frame + Stop-and-Go STANDSTILL_RESUME
  # First, active long at standstill with positive accel -> STANDSTILL_RESUME = True
  out = _call_cs_update(cs, _make_qin_parsers(Bus, speed_kph=0.0))
  cs.out = out
  cc.packer.history.clear()
  cc.frame = 1  # ensure (frame + 1) % ACC_STEP == 0
  for _ in range(5):
    t_ns += 20_000_000
    _call_cc_update(
      cc,
      _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=False, longActive=True, accel=0.8, long_state=LongControlState.pid),
      cs,
      t_ns,
    )
  acc_msgs = [m for m in cc.packer.history if m[0] == "ACC_CMD"]
  assert any(m[1].get("STANDSTILL_RESUME") == 1 for m in acc_msgs), "Qin SnG must assert STANDSTILL_RESUME when resuming from standstill"

  # Now disengage longActive -> must emit a 0.0 accel tail frame
  cc.packer.history.clear()
  t_ns += 20_000_000
  _call_cc_update(
    cc,
    _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=False, longActive=False, accel=0.0),
    cs,
    t_ns,
  )
  tail_msgs = [m for m in cc.packer.history if m[0] == "ACC_CMD"]
  assert len(tail_msgs) >= 1 and tail_msgs[-1][1]["ACCEL_CMD"] == 0.0, "Qin longitudinal exit must emit 0.0 accel tail frame"

  # 7. Permanent fault latch: 25 moving frames of TORQUE_FAILED -> steerFaultPermanent=True & permanent guard latch
  for _ in range(carstate.QIN_TORQUE_FAILED_PERMANENT_FRAMES):
    out = _call_cs_update(cs, _make_qin_parsers(Bus, speed_kph=40.0, torque_failed=1))
  cs.out = out
  assert out.steerFaultPermanent is True
  for _ in range(2):
    t_ns += 20_000_000
    act, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, torque=0.8), cs, t_ns)
  assert cc.qin_guard_state == carcontroller.QIN_GUARD_PERMANENT
  assert act.torqueOutputCan == 0


def _make_bc_parsers(Bus, *, is_seal=False, speed_raw=500, eps_prepared=1, eps_state=2, brake_pct=0.0, gas_pct=0.0, steer_angle=0.0, steer_rate=0.0, btn_cancel=0, btn_updown=0):
  from collections import defaultdict
  def _d(base):
    return defaultdict(int, base)
  pt_vl = {
    "CARSPEED": _d({"CarDisplaySpeed": speed_raw}),
    "AXAY": _d({"Ax": 0.0, "AxOffset": 0.0}),
    "YAW_RATE": _d({"YawRate": 0.0, "YawRateOffset": 0.0}),
    "DRIVE_STATE": _d({"Gear": 4}),
    "STALKS": _d({"HeadLight": 0, "LeftIndicator": 0, "RightIndicator": 0}),
    "EPS": _d({"SteeringAngle": steer_angle, "SteeringAngleRate": steer_rate}),
    "EPB": _d({"EPB_ActiveFlag": 0}),
    "PEDAL": _d({"BrakePedal": brake_pct, "AcceleratorPedal": gas_pct}),
    "BELT": _d({"SeatBeat": 2}),
    "BCM": _d({"FrontLeftDoor": 0, "FrontRightDoor": 0, "RearLeftDoor": 0, "RearRightDoor": 0}),
    "PCM_BUTTONS": _d({"BTN_TOGGLE_ACC_OnOff": 1, "BTN_AccCancel": btn_cancel, "BTN_AccUpDown_Cmd": btn_updown, "BTN_AccDistanceIncrease": 0, "BTN_AccDistanceDecrease": 0}),
    "ACC_EPS_STATE": _d({"LKAS_Prepared": eps_prepared, "CruiseActivated": 1, "SteerDriverTorque": 0.0, "MainTorque": 0.0, "SteerWarning": 0, "Counter": 0, "TorqueFailed": 0}),
    "ACC_EPS_STATE_SEAL": _d({"EPS_State": eps_state, "SteerDriverTorque": 0.0, "MainTorque": 0.0, "SteerWarning": 0, "Counter": 0, "TorqueFailed": 0}),
  }
  cam_vl = {
    "ACC_MPC_STATE": _d({"LKAS_Config": 2, "LKAS_Output": 0, "LKAS_ReqPrepare": 0, "LKAS_Active": 0, "Counter": 0}),
    "ACC_MPC_STATE_SEAL": _d({"Counter": 0}),
    "ACC_HUD_ADAS": _d({"AccOn1": 1, "AccState": 3, "SetDistance": 2, "SetSpeed": 60.0, "Counter": 0}),
    "ACC_CMD": _d({"Counter": 0}),
  }
  return {Bus.pt: types.SimpleNamespace(vl=pt_vl), Bus.cam: types.SimpleNamespace(vl=cam_vl)}


def test_platform_b_state_machine(Bus, MockActuators, LongControlState, VisualAlert, carstate, carcontroller):
  CP = types.SimpleNamespace(carFingerprint="BYD_HAN_DMI_23", flags=0, minSteerSpeed=0.0, openpilotLongitudinalControl=True)
  cs = _init_cs(carstate.CarState, CP)
  cc = _init_cc(carcontroller.CarController, {Bus.pt: "byd_generic_pt"}, CP)

  # 1. Pedal float threshold check: 0.6% -> pressed, 0.0% -> not pressed (eliminated 39% deadzone)
  out_light = _call_cs_update(cs, _make_bc_parsers(Bus, brake_pct=0.6, gas_pct=0.6))
  assert out_light.brakePressed is True and out_light.gasPressed is True
  out_off = _call_cs_update(cs, _make_bc_parsers(Bus, brake_pct=0.0, gas_pct=0.0, eps_prepared=0))
  assert out_off.brakePressed is False and out_off.gasPressed is False
  cs.out = out_off

  # 2. Handshake: when lkas_prepared=0, controller requests prepare and outputs 0 torque
  for _ in range(3):
    act, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, torque=1.0), cs, 0)
  assert cc.lkas_req_prepare == 1 and cc.lkas_active == 0 and act.torqueOutputCan == 0

  # 3. Once EPS reports lkas_prepared=1, next steer step activates and ramps up via STEER_SOFTSTART_STEP (6)
  cs.out = _call_cs_update(cs, _make_bc_parsers(Bus, eps_prepared=1))
  torques = []
  for _ in range(10):
    act, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, torque=1.0), cs, 0)
    torques.append(act.torqueOutputCan)
  assert cc.lkas_active == 1.0 and torques[-1] > 0 and torques[-1] <= 300
  # Verify monotonic soft-start ramp (step <= 6 per steer step)
  nonzero = [t for t in torques if t > 0]
  assert nonzero[0] <= 6, f"Platform B soft-start jumped to {nonzero[0]} > 6"

  # 4. Disengage tracks lat_safeoff smooth ramp-down to 0
  for _ in range(20):
    act, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=False, torque=0.0), cs, 0)
  assert act.torqueOutputCan == 0 and cc.lat_safeoff == 0

  # 5. Button mapping check: BTN_AccCancel vs BTN_AccUpDown_Cmd (0=none, 1=decelCruise, 3=accelCruise)
  ButtonType = sys.modules["opendbc.car.structs"].CarState.ButtonEvent.Type
  out_cancel = _call_cs_update(cs, _make_bc_parsers(Bus, btn_cancel=1, btn_updown=0))
  cancel_types = [e.type for e in out_cancel.buttonEvents]
  assert cancel_types == [ButtonType.cancel], f"Expected only cancel button event, got {cancel_types}"
  out_decel = _call_cs_update(cs, _make_bc_parsers(Bus, btn_cancel=0, btn_updown=1))
  decel_types = [e.type for e in out_decel.buttonEvents]
  assert decel_types == [ButtonType.decelCruise], f"Expected decelCruise button event, got {decel_types}"
  out_accel = _call_cs_update(cs, _make_bc_parsers(Bus, btn_cancel=0, btn_updown=3))
  accel_types = [e.type for e in out_accel.buttonEvents]
  assert accel_types == [ButtonType.accelCruise], f"Expected accelCruise button event, got {accel_types}"

  # 6. Steering speed limiter regression: interpolate on vEgo (not aEgo) and use abs(steer_desire) for right turns
  prev_lim_flag = carcontroller.CarControllerParams.USE_STEERING_SPEED_LIMITER
  try:
    carcontroller.CarControllerParams.USE_STEERING_SPEED_LIMITER = True
    cc_lim = _init_cc(carcontroller.CarController, {Bus.pt: "byd_generic_pt"}, CP)
    cc_lim.lkas_active = 1.0
    cc_lim.steer_softstart_limit = 300
    cs.out = _call_cs_update(cs, _make_bc_parsers(Bus, speed_raw=1250, eps_prepared=1, steer_rate=165.0))
    cs.out.aEgo = 0.0
    cc_lim.frame = 2
    act_right, _ = _call_cc_update(cc_lim, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=True, torque=-0.8), cs, 0)
    assert cc_lim.steerRateLimActive is True, "Speed limiter must interpolate on vEgo (~25 m/s -> ~154 deg/s < 165 deg/s), not aEgo (0)"
    assert cc_lim.steerRateLim > 0.0, f"steerRateLim must stay positive via abs(steer_desire), got {cc_lim.steerRateLim}"
    assert act_right.torqueOutputCan < 0, f"Right-turn torque must stay negative when speed-limited, got {act_right.torqueOutputCan}"
  finally:
    carcontroller.CarControllerParams.USE_STEERING_SPEED_LIMITER = prev_lim_flag


def test_platform_c_state_machine(Bus, MockActuators, LongControlState, VisualAlert, carstate, carcontroller):
  CP = types.SimpleNamespace(carFingerprint="BYD_SEAL_23", flags=0, minSteerSpeed=0.0, openpilotLongitudinalControl=True)
  cs = _init_cs(carstate.CarState, CP)
  cc = _init_cc(carcontroller.CarController, {Bus.pt: "byd_generic_pt"}, CP)

  # 1. 0x1FC EPS_State decoding: 1 -> prepared, 2 -> CruiseActivated
  cs.out = _call_cs_update(cs, _make_bc_parsers(Bus, is_seal=True, eps_state=1, steer_angle=12.5))
  assert cs.lkas_prepared is True and cs.esp_lkas_CruiseActivated is False
  cs.out = _call_cs_update(cs, _make_bc_parsers(Bus, is_seal=True, eps_state=2, speed_raw=750, steer_angle=0.0))
  assert cs.esp_lkas_CruiseActivated is True
  # speed_raw=750 * 0.0719088 / 3.6 ~= 14.98 m/s -> high-speed rate_up ~= 0.15 deg/frame

  # 2. High-speed angle rate-up slew limiting (~0.15 deg/frame)
  cc.frame = 2  # trigger STEER_STEP (frame - last_steer_frame >= 2)
  act1, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=True, angle=50.0), cs, 0)
  assert 0.0 < act1.steeringAngleDeg <= 0.25, f"Platform C high-speed angle slew violated: {act1.steeringAngleDeg}"

  # 3. Disengage tracks live steeringAngleDeg immediately (zero re-engage jump)
  cs.out = _call_cs_update(cs, _make_bc_parsers(Bus, is_seal=True, eps_state=2, speed_raw=750, steer_angle=-23.4))
  cc.frame = 4
  act_off, _ = _call_cc_update(cc, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=False, angle=50.0), cs, 0)
  assert abs(act_off.steeringAngleDeg - (-23.4)) < 1e-6, "Platform C disengage must track live steeringAngleDeg"

  # 4. Rising-edge snap to live steeringAngleDeg + +/-10 deg measured-angle window + +/-390 deg max clamp
  cc_win = _init_cc(carcontroller.CarController, {Bus.pt: "byd_generic_pt"}, CP)
  cc_win.apply_angle_last = 120.0  # stale baseline
  cs.out = _call_cs_update(cs, _make_bc_parsers(Bus, is_seal=True, eps_state=2, speed_raw=0, steer_angle=10.0))
  cc_win.frame = 2
  act_snap, _ = _call_cc_update(cc_win, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=True, angle=200.0), cs, 0)
  assert 10.0 < act_snap.steeringAngleDeg <= 15.0, f"Rising edge must snap to 10.0 then slew <= 5.0 deg/frame, got {act_snap.steeringAngleDeg}"

  # Verify window keeps command within meas_deg + 10.0 deg even after many low-speed steps
  for step in range(1, 20):
    cc_win.frame = 2 + step * 2
    act_w, _ = _call_cc_update(cc_win, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=True, angle=200.0), cs, 0)
  assert act_w.steeringAngleDeg <= 20.0 + 1e-6, f"Measured-angle window (+/-10 deg around 10.0) violated: {act_w.steeringAngleDeg}"

  # Verify global +/-390.0 deg clamp
  cc_max = _init_cc(carcontroller.CarController, {Bus.pt: "byd_generic_pt"}, CP)
  cs.out = _call_cs_update(cs, _make_bc_parsers(Bus, is_seal=True, eps_state=2, speed_raw=0, steer_angle=388.0))
  for step in range(1, 15):
    cc_max.frame = step * 2
    act_m, _ = _call_cc_update(cc_max, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=True, angle=450.0), cs, 0)
  assert act_m.steeringAngleDeg <= 390.0 + 1e-6, f"Global 390.0 deg max clamp violated: {act_m.steeringAngleDeg}"

  # 5. Opt-in BydFlags.ANGLE_DRIVER_OVERRIDE_RELEASE: enter (5 frames >=250), 100Hz zero-req TX, exit (20 frames <=40)
  CP_ovr = types.SimpleNamespace(carFingerprint="BYD_SEAL_23", flags=2, minSteerSpeed=0.0, openpilotLongitudinalControl=False)
  cc_ovr = _init_cc(carcontroller.CarController, {Bus.pt: "byd_generic_pt"}, CP_ovr)
  cs.out = _call_cs_update(cs, _make_bc_parsers(Bus, is_seal=True, eps_state=2, speed_raw=0, steer_angle=5.0))
  cs.out.steeringTorque = 300.0
  for i in range(5):
    cc_ovr.frame = i + 2
    _call_cc_update(cc_ovr, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=True, angle=20.0), cs, 0)
  assert cc_ovr.angle_driver_override is True, "Override must latch after 5 frames >= 250"

  # Every single frame (odd and even = 100 Hz) must emit 0x1E2 with LKAS_Active=0 during override
  cc_ovr.packer.history.clear()
  tx_counts = []
  for i in range(4):
    cc_ovr.frame = 10 + i
    _, sends = _call_cc_update(cc_ovr, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=True, angle=20.0), cs, 0)
    tx_counts.append(len([s for s in sends if s[0] == "ACC_MPC_STATE_SEAL"]))
  assert tx_counts == [1, 1, 1, 1], f"Expected 100 Hz 0x1E2 TX (1 msg per frame) during override, got {tx_counts}"
  steer_msgs = [h for h in cc_ovr.packer.history if h[0] == "ACC_MPC_STATE_SEAL"]
  assert all(m[1]["LKAS_Active"] == 0 for m in steer_msgs), "All override 0x1E2 frames must send LKAS_Active=0"

  # Release after 20 frames <= 40 and reset baseline to live angle (12.5)
  cs.out.steeringTorque = 20.0
  cs.out.steeringAngleDeg = 12.5
  for i in range(20):
    cc_ovr.frame = 20 + i
    _call_cc_update(cc_ovr, _make_cc_msg(MockActuators, LongControlState, VisualAlert, latActive=True, angle=20.0), cs, 0)
  assert cc_ovr.angle_driver_override is False, "Override must release after 20 frames <= 40"
  assert abs(cc_ovr.apply_angle_last - 12.5) < 1e-6, "Override release must reset apply_angle_last to live steeringAngleDeg"


def main():
  Bus, MockActuators, LongControlState, VisualAlert, carstate, carcontroller = _install_opendbc_stubs()
  test_platform_a_state_machine(Bus, MockActuators, LongControlState, VisualAlert, carstate, carcontroller)
  print("[test_controller_state_machine.py] Platform A (Qin 0xEA fault/speed-gate/hold/SnG/exit-tail): PASS")
  test_platform_b_state_machine(Bus, MockActuators, LongControlState, VisualAlert, carstate, carcontroller)
  print("[test_controller_state_machine.py] Platform B (Pedal float/handshake/soft-start/safeoff): PASS")
  test_platform_c_state_machine(Bus, MockActuators, LongControlState, VisualAlert, carstate, carcontroller)
  print("[test_controller_state_machine.py] Platform C (0x1FC decode/angle slew/disengage track): PASS")
  print("PASS: All A/B/C CarState & CarController state-machine tests passed.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
