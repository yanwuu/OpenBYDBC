#!/usr/bin/env python3
from math import exp

from opendbc.car import get_safety_config, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarInterfaceBase, TorqueFromLateralAccelCallbackType
from opendbc.car.byd.values import (CAR, CanBus, BydSafetyFlags, BydFlags, MPC_ACC_CAR, TORQUE_LAT_CAR, EXP_LONG_CAR,
                                    PLATFORM_HANTANG_DMEV, PLATFORM_TANG_DMI, PLATFORM_SONG_PLUS_DMI, PLATFORM_QIN_PLUS_DMI,
                                    PLATFORM_YUAN_PLUS_DMI_ATTO3, PLATFORM_SEAL_ANGLE, NEEDS_FINGERPRINT_CAR)
from opendbc.car.byd.carcontroller import CarController
from opendbc.car.byd.carstate import CarState
from opendbc.car.byd.radar_interface import RadarInterface

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType
NetworkLocation = structs.CarParams.NetworkLocation

# Standard non-linear torque curve parameters [a, b, c] for Platform B models
# Formula: steer_torque = sig(lateral_accel * a) * b + lateral_accel * c
NON_LINEAR_TORQUE_PARAMS = {
    CAR.BYD_HAN_DM_20: [1.807, 1.674, 0.04],
    CAR.BYD_HAN_EV_20: [1.807, 1.674, 0.04],
    CAR.BYD_TANG_DM: [1.807, 1.674, 0.04],
    CAR.BYD_TANG_DMI: [1.807, 1.674, 0.04],
    CAR.BYD_TANG_DMP: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PLUS_DMI_21: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PLUS_DMI_22: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PLUS_DMI_23: [1.807, 1.674, 0.04],
    CAR.BYD_SONG_PRO_DMI: [1.807, 1.674, 0.04],
    CAR.BYD_YUAN_PLUS_EV: [1.807, 1.674, 0.04],
}

import os
BYD_RADAR = os.getenv("BYD_RADAR") is not None
BYD_ENABLE_QIN_LONG = os.getenv("BYD_ENABLE_QIN_LONG", "0") in ("1", "true", "True")

class CarInterface(CarInterfaceBase):
    CarState = CarState
    CarController = CarController
    RadarInterface = RadarInterface

    @staticmethod
    def configure_torque_tune(candidate, tune, steering_angle_deadzone_deg=0.0):
        # WB_LAT_TUNE(2026.11.24): sunnypilot EnforceTorqueControl 会在 CP 构造后
        # 调用本方法覆盖 lateralTuning，通用表给的 Qin 默认值(factor 1.0/friction
        # 0.15/deadzone 0.0)会导致中心猎振。这里为秦提供正确基线，
        # 运行时的 TorqueParamsOverride 仍可在其上热覆盖 factor/friction。
        if candidate in PLATFORM_QIN_PLUS_DMI:
            tune.init('torque')
            tune.torque.friction = 0.14
            tune.torque.latAccelFactor = 2.6
            tune.torque.latAccelOffset = 0.0
            tune.torque.steeringAngleDeadzoneDeg = 0.2
        else:
            CarInterfaceBase.configure_torque_tune(candidate, tune, steering_angle_deadzone_deg)

    def update(self, can_packets):
        # TSR 限速仅在 A 平台（秦 PLUS DM-i）上从原始 0x316 byte5 读取，避免影响 B/C 平台
        if self.CP.carFingerprint in PLATFORM_QIN_PLUS_DMI:
            tsr_raw = getattr(self.CS, "_tsr_raw", 0)
            for _nanos, msgs in can_packets:
                for m in msgs:
                    if m[0] == 0x316 and len(m[1]) >= 6:
                        tsr_raw = m[1][5]
            self.CS._tsr_raw = tsr_raw
        return super().update(can_packets)

    def torque_from_lateral_accel_siglin(self, lateral_acceleration: float,
                                         torque_params: structs.CarParams.LateralTorqueTuning) -> float:

        def sig(val):
            # https://timvieira.github.io/blog/post/2014/02/11/exp-normalize-trick
            if val >= 0:
                return 1 / (1 + exp(-val)) - 0.5
            else:
                z = exp(val)
                return z / (1 + z) - 0.5

        # The "lat_accel vs torque" relationship is assumed to be the sum of "sigmoid + linear" curves
        # An important thing to consider is that the slope at 0 should be > 0 (ideally >1)
        # This has big effect on the stability about 0 (noise when going straight)
        non_linear_torque_params = NON_LINEAR_TORQUE_PARAMS.get(self.CP.carFingerprint)
        assert non_linear_torque_params, "The params are not defined"
        a, b, c = non_linear_torque_params
        steer_torque = (sig(lateral_acceleration * a) * b) + (lateral_acceleration * c)
        return float(steer_torque)

    def torque_from_lateral_accel(self) -> TorqueFromLateralAccelCallbackType:
        if self.CP.carFingerprint in NON_LINEAR_TORQUE_PARAMS:
            return self.torque_from_lateral_accel_siglin
        else:
            return self.torque_from_lateral_accel_linear

    @staticmethod
    def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams: # type: ignore
        ret.brand = "byd"
        # The F4/H7 Panda firmware in this tree uses official SAFETY_BYD (35).
        # Use the real Qin safety model so 0xEB/0x316 are checked, cached, and
        # substituted into the stock camera stream by Panda's transform hook.
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.byd)]

        ret.dashcamOnly = False
        #disable simple pt radar due to mpc solver issue in official OP. It works with carrot/sunny/forg.
        if BYD_RADAR:
            ret.radarUnavailable = False
        else:
            ret.radarUnavailable = True #candidate not in PT_RADAR_CAR


        if 0x418 in fingerprint[CanBus.ESC]:
            ret.flags |= BydFlags.ENABLE_BSM.value
        ret.transmissionType = TransmissionType.direct

        ret.minEnableSpeed = -1.
        ret.minSteerSpeed = 0.1 * CV.KPH_TO_MS

        ret.steerActuatorDelay = 0.05
        ret.steerLimitTimer = 0.4

        if candidate in PLATFORM_HANTANG_DMEV:
            ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.HAN_TANG_DMEV.value
        elif candidate in PLATFORM_TANG_DMI:
            ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.TANG_DMI.value
        elif candidate in PLATFORM_SONG_PLUS_DMI:
            ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.SONG_PLUS_DMI.value
        elif candidate in PLATFORM_QIN_PLUS_DMI:
            ret.safetyConfigs[0].safetyParam |= (BydSafetyFlags.QIN_PLUS_DMI.value |
                                                 BydSafetyFlags.QIN_REVERSED_ACC_CAN.value)
        elif candidate in PLATFORM_YUAN_PLUS_DMI_ATTO3:
            ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.YUAN_PLUS_DMI_ATTO3.value
        elif candidate in PLATFORM_SEAL_ANGLE:
            ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.SEAL.value
            ret.steerControlType = structs.CarParams.SteerControlType.angle

        if candidate in MPC_ACC_CAR:
            ret.networkLocation = NetworkLocation.fwdCamera

        if candidate in PLATFORM_QIN_PLUS_DMI:
            ret.networkLocation = NetworkLocation.fwdCamera
            # Qin PC uses the same short actuator-delay base as the proven host
            # configuration. The model stack adds its own smoothing/processing
            # allowance, so 0.05 s here produces about 0.28 s total prediction.
            # Leaving this at 0.20 s double-counted delay and amplified the
            # alternating high-speed corrections seen in the 2026-10-06 log.
            ret.steerActuatorDelay = 0.05

        use_torque_lat = candidate in TORQUE_LAT_CAR

        if candidate in PLATFORM_QIN_PLUS_DMI:
            # Qin uses the standard linear torque model. These conservative
            # initial values match the effective parameters observed in the
            # running Qin C3 logs and remain compatible with live learning.
            ret.lateralTuning.init('torque')
            ret.lateralTuning.torque.friction = 0.14
            ret.lateralTuning.torque.latAccelFactor = 2.6
            ret.lateralTuning.torque.latAccelOffset = 0.0
            # WB_LAT_TUNE(2026.11.24): 中心死区 0.2°，抑制直道居中的
            # 1.9Hz 中心猎振（画龙/方向盘抖动）。注意：TorqueParamsOverride
            # 只覆盖 latAccelFactor/friction，不会覆盖此值。
            ret.lateralTuning.torque.steeringAngleDeadzoneDeg = 0.2
        elif use_torque_lat:
            CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
        else:
            ret.lateralTuning.init('pid')
            ret.lateralTuning.pid.kpBP, ret.lateralTuning.pid.kiBP = [[8.3 , 27.8], [8.3 , 27.8]]
            ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV   = [[0.6 ,  0.3], [0.2 ,  0.1]]
            ret.lateralTuning.pid.kf = 0.000072

        use_experimental_long = candidate in EXP_LONG_CAR
        if candidate in PLATFORM_QIN_PLUS_DMI:
            use_experimental_long = use_experimental_long and BYD_ENABLE_QIN_LONG

        ret.alphaLongitudinalAvailable = use_experimental_long
        ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
        if ret.openpilotLongitudinalControl:
            ret.safetyConfigs[0].safetyParam |= BydSafetyFlags.LONG_CONTROL.value

        # SP1 (openpilot 0.10+): LongitudinalPIDTuning deprecated kpBP/kpV; longitudinal uses feedforward + ki only.
        # (20261125 实测秦 aEgo 噪声大，kpV 已确认应为 0，仅保留 kiBP/kiV。)
        ret.longitudinalTuning.kiBP = [0.]
        ret.longitudinalTuning.kiV  = [0.3]

        if candidate not in NEEDS_FINGERPRINT_CAR:
            ret.minSteerSpeed = 0
            ret.autoResumeSng = True
            ret.stopAccel = -0.5
            ret.longitudinalActuatorDelay = 0.5
        else:
            ret.dashcamOnly = True

        return ret

    @staticmethod
    def _get_params_sp(stock_cp, ret, candidate, fingerprint, car_fw, alpha_long, is_release_sp, docs):
        # BYD: 让 ICBM 开关在 UI 中可选。按键注入本体尚未移植，
        # 打开后仅解锁 SCC / 自定义 ACC 步长等依赖项。
        ret.intelligentCruiseButtonManagementAvailable = True
        return ret


# byd tuning suggestions
# torque mode (linear):
#   -Start with P = 1.0 and I = 0, FRICTION = 0, change the LAT_ACCEL_FACTOR until
#    vehicle can just about to go thought a medium curve at medium speed(say 50kph)
#   -Find a straight road and tune FRICTION until car stay in same position of lane,
#    don't worry if car hugs to left or right.
#   -I = 0.1 (default) then try. Keep tuning all values until you get a good enough
#    result. Commaai's PI loop have a funny anti-wind up method.
#   -Add the steering angle speed (angle slew rate) to stop the control loop from
#    tuning wheel too sharp.
