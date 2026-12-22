from dataclasses import dataclass, field
from enum import IntFlag
from opendbc.car import Bus, DbcDict, PlatformConfig, Platforms, CarSpecs
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_MAX = 300
  STEER_DELTA_UP = 7
  STEER_DELTA_DOWN = 10

  STEER_DRIVER_ALLOWANCE = 68
  STEER_DRIVER_MULTIPLIER = 3
  STEER_DRIVER_FACTOR = 1
  STEER_ERROR_MAX = 50

  STEER_STEP = 2  # 100/2 = 50Hz
  STEER_SOFTSTART_STEP = 6  # 20ms(50Hz) * 300 / 6 = 1000ms

  ACC_STEP = 2  # 50Hz
  ACCEL_MAX = 2.0
  ACCEL_MIN = -3.5

  K_DASHSPEED = 0.0719088  # convert pulse to kph
  USE_STEERING_SPEED_LIMITER = True

  # op long control
  K_accel_jerk_upper = 0.1
  K_accel_jerk_lower = 0.5
  K_jerk_xp = [4, 10, 20, 40, 80]  # meters
  K_jerk_base_lower_fp = [-2.3, -1.8, -1.4, -1.0, -0.4]
  K_jerk_base_upper_fp = [0.8, 0.7, 0.6, 0.3, 0.2]

  def __init__(self, CP):
    pass


class AngleControllerParams:
  """C-platform (0x1E2 / 0x1FC) angle steering limits aligned with safety/modes/byd.h."""
  STEER_STEP = 2  # 50Hz
  ACC_STEP = 2    # 50Hz
  STEER_ANGLE_MAX = 640.0
  STEER_ANGLE_RATE_UP_BP = [0.0, 5.0, 15.0]    # m/s
  STEER_ANGLE_RATE_UP_V = [5.0, 0.8, 0.15]     # deg/frame @ 50Hz
  STEER_ANGLE_RATE_DOWN_BP = [0.0, 5.0, 15.0]  # m/s
  STEER_ANGLE_RATE_DOWN_V = [5.0, 3.5, 0.4]    # deg/frame @ 50Hz
  MAX_TORQUE_NM = 3.0
  ACCEL_MAX = 2.0
  ACCEL_MIN = -3.5


class QinControllerParams:
  """Qin PLUS DM-i 0xEB raw-count limits validated against the 2026-12-21 road logs."""
  STEER_MAX = 1000
  STEER_APPLICATION_MAX = STEER_MAX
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

  def __init__(self, CP=None):
    pass


class BydSafetyFlags(IntFlag):
  """Bitmask synced 1:1 with opendbc/safety/modes/byd.h (zero bit collisions)."""
  HAN_TANG_DMEV = 0x1           # Pre-2021 Han/Tang with Veoneer MPC/radar
  TANG_DMI = 0x2                # Tang DM-i / DM-p (0x316/0x318)
  SONG_PLUS_DMI = 0x4           # Song PLUS / PRO DM-i (0x316/0x318)
  QIN_PLUS_DMI_LEGACY = 0x8     # Legacy Qin PLUS DM-i flag
  QIN_PLUS_DMI = 0x10           # Platform A: Qin PLUS DM-i 0xEA/0xEB
  SEAL = 0x20                   # Platform C: Seal / Qin L / Frigate 07 / Tengshi D9 (0x1E2/0x1FC)
  YUAN_PLUS_DMI_ATTO3 = 0x40    # Yuan PLUS / ATTO 3 (decoupled from QIN_PLUS_DMI)
  LONG_CONTROL = 0x80           # Enable Panda TX for 0x32E longitudinal control
  QIN_REVERSED_ACC_CAN = 0x100  # Reversed ACC bus harness topology (decoupled from TANG_DMI)


class BydFlags(IntFlag):
  ENABLE_BSM = 1
  ANGLE_DRIVER_OVERRIDE_RELEASE = 2


@dataclass
class BydCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class BydPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: "byd_generic_pt"})


def _dbc_qin() -> DbcDict:
  return {Bus.pt: "byd_qzj05", Bus.cam: "byd_qzj05"}


def _dbc_han_tang() -> DbcDict:
  return {Bus.pt: "byd_generic_pt", Bus.radar: "byd_tangdm_radar"}


def _dbc_c_angle() -> DbcDict:
  return {Bus.pt: "byd_generic_pt"}


class CAR(Platforms):
  # =========================================================================
  # Platform A: 0xEA / 0xEB Torque (5 models - Road-Tested 2026-12-21 Baseline)
  # =========================================================================
  BYD_QIN_PLUS_DMI_21 = BydPlatformConfig(
    [BydCarDocs("BYD QIN PLUS DMI 21")],
    CarSpecs(wheelbase=2.718, steerRatio=19.5, centerToFrontRatio=0.44, tireStiffnessFactor=0.96),
    dbc_dict=_dbc_qin(),
  )
  BYD_QIN_PLUS_DMI_22 = BydPlatformConfig(
    [BydCarDocs("BYD QIN PLUS DMI 22")],
    CarSpecs(wheelbase=2.718, steerRatio=19.5, centerToFrontRatio=0.44, tireStiffnessFactor=0.96),
    dbc_dict=_dbc_qin(),
  )
  BYD_QIN_PLUS_DMI_23 = BydPlatformConfig(
    [BydCarDocs("BYD QIN PLUS DMI 23")],
    CarSpecs(wheelbase=2.718, steerRatio=19.5, centerToFrontRatio=0.44, tireStiffnessFactor=0.96),
    dbc_dict=_dbc_qin(),
  )
  BYD_QIN_PLUS_DMI_24 = BydPlatformConfig(
    [BydCarDocs("BYD QIN PLUS DMI 24")],
    CarSpecs(wheelbase=2.718, steerRatio=19.5, centerToFrontRatio=0.44, tireStiffnessFactor=0.96),
    dbc_dict=_dbc_qin(),
  )
  BYD_QIN_PLUS_DMI_25 = BydPlatformConfig(
    [BydCarDocs("BYD QIN PLUS DMI 25")],
    CarSpecs(wheelbase=2.718, steerRatio=19.5, centerToFrontRatio=0.44, tireStiffnessFactor=0.96),
    dbc_dict=_dbc_qin(),
  )

  # =========================================================================
  # Platform B: 0x316 / 0x318 Torque / PID (33 models: 30 with FP + 3 needs FP)
  # =========================================================================
  BYD_HAN_DM_20 = BydPlatformConfig(
    [BydCarDocs("BYD HAN DM 20")],
    CarSpecs(wheelbase=2.920, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_HAN_EV_20 = BydPlatformConfig(
    [BydCarDocs("BYD HAN EV 20")],
    CarSpecs(wheelbase=2.959, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_HAN_DMI_21 = BydPlatformConfig(
    [BydCarDocs("BYD HAN DMI 21")],
    CarSpecs(wheelbase=2.920, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_HAN_DMI_22 = BydPlatformConfig(
    [BydCarDocs("BYD HAN DMI 22")],
    CarSpecs(wheelbase=2.920, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_HAN_DMI_22J = BydPlatformConfig(
    [BydCarDocs("BYD HAN DMI 22J")],
    CarSpecs(wheelbase=2.920, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_HAN_DMI_22R = BydPlatformConfig(
    [BydCarDocs("BYD HAN DMI 22R")],
    CarSpecs(wheelbase=2.920, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_HAN_DMI_23 = BydPlatformConfig(
    [BydCarDocs("BYD HAN DMI 23")],
    CarSpecs(wheelbase=2.920, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_HAN_DMI_24 = BydPlatformConfig(
    [BydCarDocs("BYD HAN DMI 24")],
    CarSpecs(wheelbase=2.920, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_HAN_DMI_25 = BydPlatformConfig(
    [BydCarDocs("BYD HAN DMI 25")],
    CarSpecs(wheelbase=2.920, steerRatio=16.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )

  BYD_TANG_DM = BydPlatformConfig(
    [BydCarDocs("BYD TANG DM")],
    CarSpecs(wheelbase=2.820, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_TANG_DMI_21 = BydPlatformConfig(
    [BydCarDocs("BYD TANG DMI 21")],
    CarSpecs(wheelbase=2.820, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_TANG_DMI_22 = BydPlatformConfig(
    [BydCarDocs("BYD TANG DMI 22")],
    CarSpecs(wheelbase=2.820, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_TANG_DMI_23 = BydPlatformConfig(
    [BydCarDocs("BYD TANG DMI 23")],
    CarSpecs(wheelbase=2.820, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_TANG_DMI_24 = BydPlatformConfig(
    [BydCarDocs("BYD TANG DMI 24")],
    CarSpecs(wheelbase=2.820, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_TANG_DMI_25 = BydPlatformConfig(
    [BydCarDocs("BYD TANG DMI 25")],
    CarSpecs(wheelbase=2.820, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_TANG_DMP_22 = BydPlatformConfig(
    [BydCarDocs("BYD TANG DMP 22")],
    CarSpecs(wheelbase=2.820, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )
  BYD_TANG_DMP_23 = BydPlatformConfig(
    [BydCarDocs("BYD TANG DMP 23")],
    CarSpecs(wheelbase=2.820, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_han_tang(),
  )

  BYD_SONG_PLUS_DMI_21 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PLUS DMI 21")],
    CarSpecs(wheelbase=2.765, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_SONG_PLUS_DMI_22 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PLUS DMI 22")],
    CarSpecs(wheelbase=2.765, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_SONG_PLUS_DMI_23 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PLUS DMI 23")],
    CarSpecs(wheelbase=2.765, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_SONG_PLUS_DMI_24 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PLUS DMI 24")],
    CarSpecs(wheelbase=2.765, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_SONG_PLUS_DMI_25 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PLUS DMI 25")],
    CarSpecs(wheelbase=2.765, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )

  BYD_SONG_PRO_DMI_21 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PRO DMI 21")],
    CarSpecs(wheelbase=2.712, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_SONG_PRO_DMI_22 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PRO DMI 22")],
    CarSpecs(wheelbase=2.712, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_SONG_PRO_DMI_23 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PRO DMI 23")],
    CarSpecs(wheelbase=2.712, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_SONG_PRO_DMI_24 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PRO DMI 24")],
    CarSpecs(wheelbase=2.712, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_SONG_PRO_DMI_25 = BydPlatformConfig(
    [BydCarDocs("BYD SONG PRO DMI 25")],
    CarSpecs(wheelbase=2.712, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )

  BYD_YUAN_PLUS_DMI_21 = BydPlatformConfig(
    [BydCarDocs("BYD YUAN PLUS DMI 21")],
    CarSpecs(wheelbase=2.720, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_YUAN_PLUS_DMI_22 = BydPlatformConfig(
    [BydCarDocs("BYD YUAN PLUS DMI 22")],
    CarSpecs(wheelbase=2.720, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_YUAN_PLUS_DMI_23 = BydPlatformConfig(
    [BydCarDocs("BYD YUAN PLUS DMI 23")],
    CarSpecs(wheelbase=2.720, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_YUAN_PLUS_DMI_24 = BydPlatformConfig(
    [BydCarDocs("BYD YUAN PLUS DMI 24")],
    CarSpecs(wheelbase=2.720, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )
  BYD_YUAN_PLUS_DMI_25 = BydPlatformConfig(
    [BydCarDocs("BYD YUAN PLUS DMI 25")],
    CarSpecs(wheelbase=2.720, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )

  BYD_QIN_PRO = BydPlatformConfig(
    [BydCarDocs("BYD QIN PRO")],
    CarSpecs(wheelbase=2.718, steerRatio=15.0, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
  )

  # =========================================================================
  # Platform C: 0x1E2 / 0x1FC Angle Control (10 models: 6 with FP + 4 needs FP)
  # =========================================================================
  BYD_SEAL_23 = BydPlatformConfig(
    [BydCarDocs("BYD SEAL 23")],
    CarSpecs(wheelbase=2.920, steerRatio=15.2, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_SEAL_EV_22 = BydPlatformConfig(
    [BydCarDocs("BYD SEAL EV 22")],
    CarSpecs(wheelbase=2.920, steerRatio=15.2, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_SEAL_06_DMI = BydPlatformConfig(
    [BydCarDocs("BYD SEAL 06 DMI")],
    CarSpecs(wheelbase=2.790, steerRatio=15.2, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_SEAL_07_DMI = BydPlatformConfig(
    [BydCarDocs("BYD SEAL 07 DMI")],
    CarSpecs(wheelbase=2.900, steerRatio=15.2, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_QIN_L_DMI = BydPlatformConfig(
    [BydCarDocs("BYD QIN L DMI")],
    CarSpecs(wheelbase=2.790, steerRatio=15.2, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_SONG_L_DMI_24 = BydPlatformConfig(
    [BydCarDocs("BYD SONG L DMI 24")],
    CarSpecs(wheelbase=2.782, steerRatio=15.2, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_FRIGATE_07_DMI = BydPlatformConfig(
    [BydCarDocs("BYD FRIGATE 07 DMI")],
    CarSpecs(wheelbase=2.820, steerRatio=15.2, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_TENGSHI_D9_22 = BydPlatformConfig(
    [BydCarDocs("BYD TENGSHI D9 22")],
    CarSpecs(wheelbase=3.110, steerRatio=15.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_TENGSHI_D9_22R = BydPlatformConfig(
    [BydCarDocs("BYD TENGSHI D9 22R")],
    CarSpecs(wheelbase=3.110, steerRatio=15.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )
  BYD_TENGSHI_D9_24 = BydPlatformConfig(
    [BydCarDocs("BYD TENGSHI D9 24")],
    CarSpecs(wheelbase=3.110, steerRatio=15.8, centerToFrontRatio=0.44, tireStiffnessFactor=1.0),
    dbc_dict=_dbc_c_angle(),
  )


class LKASConfig:
  DISABLE = 0
  ALARM = 1
  LKA = 2
  ALARM_AND_LKA = 3


class CanBus:
  ESC = 0
  MRR = 1
  MPC = 2


FW_QUERY_CONFIG = FwQueryConfig(
  requests=[
    Request(
      [StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      bus=CanBus.ESC,
    ),
  ],
  fw_version_regex=b"",
)

# =============================================================================
# Platform Groupings (A / B / C)
# =============================================================================
PLATFORM_QIN_PLUS_DMI = {
  CAR.BYD_QIN_PLUS_DMI_21, CAR.BYD_QIN_PLUS_DMI_22, CAR.BYD_QIN_PLUS_DMI_23,
  CAR.BYD_QIN_PLUS_DMI_24, CAR.BYD_QIN_PLUS_DMI_25,
}

PLATFORM_HANTANG_DMEV = {
  CAR.BYD_HAN_DM_20, CAR.BYD_HAN_EV_20, CAR.BYD_TANG_DM,
  CAR.BYD_HAN_DMI_21, CAR.BYD_HAN_DMI_22, CAR.BYD_HAN_DMI_22R,
  CAR.BYD_HAN_DMI_23, CAR.BYD_HAN_DMI_24, CAR.BYD_HAN_DMI_25,
}

PLATFORM_TANG_DMI = {
  CAR.BYD_TANG_DMI_21, CAR.BYD_TANG_DMI_22, CAR.BYD_TANG_DMI_23,
  CAR.BYD_TANG_DMI_24, CAR.BYD_TANG_DMI_25,
  CAR.BYD_TANG_DMP_22, CAR.BYD_TANG_DMP_23,
}

PLATFORM_SONG_PLUS_DMI = {
  CAR.BYD_SONG_PLUS_DMI_21, CAR.BYD_SONG_PLUS_DMI_22, CAR.BYD_SONG_PLUS_DMI_23,
  CAR.BYD_SONG_PLUS_DMI_24, CAR.BYD_SONG_PLUS_DMI_25,
  CAR.BYD_SONG_PRO_DMI_21, CAR.BYD_SONG_PRO_DMI_22, CAR.BYD_SONG_PRO_DMI_23,
  CAR.BYD_SONG_PRO_DMI_24, CAR.BYD_SONG_PRO_DMI_25,
  CAR.BYD_QIN_PRO,
}

PLATFORM_YUAN_PLUS_DMI_ATTO3 = {
  CAR.BYD_YUAN_PLUS_DMI_21, CAR.BYD_YUAN_PLUS_DMI_22, CAR.BYD_YUAN_PLUS_DMI_23,
  CAR.BYD_YUAN_PLUS_DMI_24, CAR.BYD_YUAN_PLUS_DMI_25,
}

PLATFORM_SEAL_ANGLE = {
  CAR.BYD_SEAL_23, CAR.BYD_SEAL_EV_22, CAR.BYD_SEAL_06_DMI, CAR.BYD_SEAL_07_DMI,
  CAR.BYD_QIN_L_DMI, CAR.BYD_SONG_L_DMI_24, CAR.BYD_FRIGATE_07_DMI,
  CAR.BYD_TENGSHI_D9_22, CAR.BYD_TENGSHI_D9_22R, CAR.BYD_TENGSHI_D9_24,
  CAR.BYD_HAN_DMI_22J,
}

# =============================================================================
# Open-Source Maturity Tiers (48 models total = 5 + 36 + 7)
# =============================================================================
VERIFIED_ROAD_TESTED_CAR = set(PLATFORM_QIN_PLUS_DMI)  # 5 models

NEEDS_FINGERPRINT_CAR = {
  CAR.BYD_HAN_DMI_22J, CAR.BYD_HAN_DMI_22R, CAR.BYD_QIN_PRO,
  CAR.BYD_SEAL_07_DMI, CAR.BYD_SEAL_EV_22, CAR.BYD_SONG_L_DMI_24,
  CAR.BYD_TENGSHI_D9_22R,
}  # 7 models

COMMUNITY_READY_CAR = set(CAR) - VERIFIED_ROAD_TESTED_CAR - NEEDS_FINGERPRINT_CAR  # 36 models

# Powertrain CAN bus accessible in MPC connector
MPC_ACC_CAR = PLATFORM_HANTANG_DMEV | PLATFORM_TANG_DMI | PLATFORM_SEAL_ANGLE

# Powertrain CAN bus contains MRR radar tracks
PT_RADAR_CAR = PLATFORM_HANTANG_DMEV | PLATFORM_TANG_DMI

# Lateral torque control (all A & B models except Yuan/Song Pro PID if desired)
TORQUE_LAT_CAR = PLATFORM_QIN_PLUS_DMI | PLATFORM_HANTANG_DMEV | PLATFORM_TANG_DMI | {
  CAR.BYD_SONG_PLUS_DMI_21, CAR.BYD_SONG_PLUS_DMI_22, CAR.BYD_SONG_PLUS_DMI_23,
  CAR.BYD_SONG_PLUS_DMI_24, CAR.BYD_SONG_PLUS_DMI_25,
}

# Pure openpilot longitudinal control (0x32E) supported when alpha_long enabled
EXP_LONG_CAR = set(CAR) - NEEDS_FINGERPRINT_CAR

DBC = CAR.create_dbc_map()

if __name__ == "__main__":
  cars = sorted(doc.name for platform in CAR for doc in platform.config.car_docs)
  for c in cars:
    print(c)
