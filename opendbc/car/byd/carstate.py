import copy
import numpy as np
import time

#-----disabled for pytests-----
#from datetime import datetime, timedelta
#import subprocess
#from openpilot.common.time_helpers import system_time_valid
#from openpilot.common.swaglog import cloudlog

from opendbc.can import CANDefine, CANParser

from opendbc.car.common.conversions import Conversions as CV
#from opendbc.car.common.numpy_fast import mean
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.byd.values import DBC, CanBus, LKASConfig, CarControllerParams, QinControllerParams, BydFlags, PLATFORM_QIN_PLUS_DMI, PLATFORM_SEAL_ANGLE

import os
BYD_RADAR = os.getenv("BYD_RADAR") is not None

import openpilot.cereal.messaging as messaging

ButtonType = structs.CarState.ButtonEvent.Type

# A single 0xEA TORQUE_FAILED sample can appear while the EPS changes between
# active, prepare and standstill states. Only promote it to a permanent fault
# after it persists for half a second while the vehicle is moving.
QIN_TORQUE_FAILED_PERMANENT_FRAMES = 25
QIN_STEERING_RATE_HZ = 100.0
QIN_STEERING_RATE_MAX_DEG = 200.0

class CarState(CarStateBase):
    def __init__(self, CP, CP_SP):
        super().__init__(CP, CP_SP)

        can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
        self.qin_alt = CP.carFingerprint in PLATFORM_QIN_PLUS_DMI
        self.seal_angle = CP.carFingerprint in PLATFORM_SEAL_ANGLE
        self.esc_eps_seal = {}
        self.cam_lkas_seal = {}
        gear_signal = "GEAR" if self.qin_alt else "Gear"
        self.shifter_values = can_define.dv["DRIVE_STATE"][gear_signal]

        if self.qin_alt:
            self.lkas_blocked = False
            self.lkas_active = False
            self.lkas_prepare = False
            self.lkas_wait_init = False
            self.qin_torque_failed_raw = False
            self.qin_torque_failed_frames = 0
            self.driver_torque = 0
            self.output_torque = 0
            self.prev_angle = 0.0
            self.qin_angle_initialized = False
            self.hma = self.lss_state = 0
            self.lkas_x02_1 = self.lkas_x05_1 = 0
            self.lkas_x08_1 = self.lkas_x08_2 = 0
            self.lkas_x02_2 = self.lkas_x02_3 = 0
            self.lkas_x08_3 = self.lkas_x04_1 = 0
            self.lka_on = False
            self.cam_lkas_alt = None
            self.cam_hud_msg = None
            self.cam_acc_msg = None
            self.cam_aeb_msg = None
            self.radar_has_lead = False
            self.yaw_rate = self.ax = self.ay = 0.0
            # Some Qin ACC firmware briefly clears ACC_ON1/ACC_ON2 while the
            # brake pedal is held. Preserve an already-established ACC-main
            # session only for that brake interval so MADS can apply the user's
            # Steering Mode on Brake setting. This must never create a new
            # lateral session when ACC main was previously off.
            self.qin_cruise_available = False

        self.speed_kph = 0

        # Qin 0x3B0 方向盘 ACC 摇杆编码状态（buttonEvents 边沿检测用）
        self.qin_btn_code = 0

        self.mpc_lkas_config = 0

        self.acc_hud_adas_counter = 0
        self.acc_mpc_state_counter = 0
        self.acc_cmd_counter = 0

        self.eps_warning = False

        self.acc_active_last = False
        self.low_speed_alert = False
        self.lkas_allowed_speed = False

        self.lkas_prepared = False  #318, EPS to OP
        self.acc_state = 0
        self.adas_set_dist = 0

        self.mpc_laks_output = 0
        self.mpc_laks_active = False
        self.mpc_laks_reqprepare = False

        #self.prev_angle = 0

        self.cam_lkas = 0
        self.cam_acc = 0
        self.esc_eps = 0

        self.setTimeDelay = 100

        self.mrr_leading_dist = 0

        self.btn_acc_cancel = 0
        self.btn_acc_set_reset = 0
        self.btn_acc_dist_inc = 0
        self.btn_acc_dist_dec = 0

        self.prev_steeringAngleDeg = 0
        #self.steeringRate = 0.0
        self.steeringRateDegAbs = 0
        self.esp_lkas_CruiseActivated = False


        self.sm = messaging.SubMaster(['accelerometer'])
        self.last_imu_time = 0
        self.imu_timeout = 1.0




    def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]: # type: ignore
        cp = can_parsers[Bus.pt]
        cp_cam = can_parsers[Bus.cam]

        if self.qin_alt:
            return self._update_qin(cp, cp_cam)

        ret = structs.CarState()
        ret_sp = structs.CarStateSP()

        self.sm.update(0)

        if self.seal_angle:
            eps_seal = cp.vl["ACC_EPS_STATE_SEAL"]
            eps_state = int(eps_seal["EPS_State"])
            self.lkas_prepared = (eps_state == 1)
            self.esp_lkas_CruiseActivated = (eps_state == 2)
        else:
            self.lkas_prepared = cp.vl["ACC_EPS_STATE"]["LKAS_Prepared"]
            self.esp_lkas_CruiseActivated = cp.vl["ACC_EPS_STATE"]["CruiseActivated"]

        self.mpc_lkas_config = int(cp_cam.vl["ACC_MPC_STATE"]["LKAS_Config"])
        lkas_config_isAccOn = (self.mpc_lkas_config != LKASConfig.DISABLE)
        lkas_isMainSwOn = bool(cp.vl["PCM_BUTTONS"]["BTN_TOGGLE_ACC_OnOff"])
        self.lkas_isMainSwOn = bool(cp.vl["PCM_BUTTONS"]["BTN_TOGGLE_ACC_OnOff"])
        lkas_hud_AccOn1 = bool(cp_cam.vl["ACC_HUD_ADAS"]["AccOn1"])
        self.acc_state  = cp_cam.vl["ACC_HUD_ADAS"]["AccState"]
        self.adas_set_dist = cp_cam.vl["ACC_HUD_ADAS"]["SetDistance"]

        prev_btn_acc_cancel = self.btn_acc_cancel
        prev_btn_acc_set_reset = self.btn_acc_set_reset
        prev_btn_acc_dist_inc = self.btn_acc_dist_inc
        prev_btn_acc_dist_dec = self.btn_acc_dist_dec

        self.btn_acc_cancel = cp.vl["PCM_BUTTONS"]["BTN_AccCancel"]
        self.btn_acc_set_reset = cp.vl["PCM_BUTTONS"]["BTN_AccUpDown_Cmd"]
        self.btn_acc_dist_inc = cp.vl["PCM_BUTTONS"]["BTN_AccDistanceIncrease"]
        self.btn_acc_dist_dec = cp.vl["PCM_BUTTONS"]["BTN_AccDistanceDecrease"]

        # use wheels averages if you like
        # ret.wheelSpeeds = self.get_wheel_speeds(
        #     cp.vl["IPB"]["WheelSpeed_FL"],
        #     cp.vl["IPB"]["WheelSpeed_FR"],
        #     cp.vl["IPB"]["WheelSpeed_RL"],
        #     cp.vl["IPB"]["WheelSpeed_RR"],
        # )
        #speed_kph = mean([ret.wheelSpeeds.fl, ret.wheelSpeeds.fr, ret.wheelSpeeds.rl, ret.wheelSpeeds.rr])

        # use dash speedo as speed reference
        speed_raw = int(cp.vl["CARSPEED"]["CarDisplaySpeed"])
        speed_raw_kph = speed_raw * CarControllerParams.K_DASHSPEED
        correct_factor = np.interp(speed_raw_kph, [30, 60, 90, 120], [1., 1., 1., 1.])
        self.speed_kph = speed_raw_kph * correct_factor

        ret.vEgoRaw = float(self.speed_kph * CV.KPH_TO_MS) # KPH to m/s
        ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

        imu_data_valid = False
        if self.sm.recv_frame['accelerometer'] > 0:
            acc_msg = self.sm['accelerometer']
            imu_time = self.sm.recv_time['accelerometer']
            current_time = time.time()
            if (current_time - imu_time) < self.imu_timeout:
                imu_data_valid = True
                self.last_imu_time = current_time

        if imu_data_valid:
            acc_v = acc_msg.acceleration.v
            ret.aEgo = -acc_v[2]
        else:
            ret.aEgo = cp.vl["AXAY"]["Ax"] - cp.vl["AXAY"]["AxOffset"]

        ret.yawRate = cp.vl["YAW_RATE"]["YawRate"] - cp.vl["YAW_RATE"]["YawRateOffset"]

        ret.standstill = (speed_raw == 0)

        if self.CP.minSteerSpeed > 0:
            if self.speed_kph > 0.5:
                self.lkas_allowed_speed = True
            elif self.speed_kph < 0.1:
                self.lkas_allowed_speed = False
        else:
            self.lkas_allowed_speed = True

        can_gear = int(cp.vl["DRIVE_STATE"]["Gear"])
        ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))

        ret.genericToggle = bool(cp.vl["STALKS"]["HeadLight"])
        if self.CP.flags & BydFlags.ENABLE_BSM:
            ret.leftBlindspot = bool(cp.vl["BSD_RADAR"]["LEFT_APPROACH"])
            ret.rightBlindspot = bool(cp.vl["BSD_RADAR"]["RIGHT_APPROACH"])

        ret.leftBlinker = bool(cp.vl["STALKS"]["LeftIndicator"])
        ret.rightBlinker = bool(cp.vl["STALKS"]["RightIndicator"])

        ret.steeringAngleOffsetDeg = 0
        ret.steeringAngleDeg = cp.vl["EPS"]["SteeringAngle"]

        self.steeringRateDegAbs = cp.vl["EPS"]["SteeringAngleRate"]
        ret.steeringRateDeg = self.steeringRateDegAbs

        if self.seal_angle:
            eps_seal = cp.vl["ACC_EPS_STATE_SEAL"]
            ret.steeringTorque = eps_seal["SteerDriverTorque"]
            ret.steeringTorqueEps = eps_seal["MainTorque"]
            self.eps_warning = bool(eps_seal["SteerWarning"])
            self.eps_state_counter = int(eps_seal["Counter"])
        else:
            ret.steeringTorque = cp.vl["ACC_EPS_STATE"]["SteerDriverTorque"]
            ret.steeringTorqueEps = cp.vl["ACC_EPS_STATE"]["MainTorque"]
            self.eps_warning = bool(cp.vl["ACC_EPS_STATE"]["SteerWarning"])
            self.eps_state_counter = int(cp.vl["ACC_EPS_STATE"]["Counter"])

        ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > 48, 3)

        ret.parkingBrake = (cp.vl["EPB"]["EPB_ActiveFlag"] == 1)

        brake = float(cp.vl["PEDAL"]["BrakePedal"])
        ret.brakePressed = brake > 0.5

        ret.seatbeltUnlatched = (cp.vl["BELT"]["SeatBeat"] != 2) # 1:unfasten, 2:fasten

        ret.doorOpen = any([cp.vl["BCM"]["FrontLeftDoor"], cp.vl["BCM"]["FrontRightDoor"],
                            cp.vl["BCM"]["RearLeftDoor"],  cp.vl["BCM"]["RearRightDoor"]])

        gas = float(cp.vl["PEDAL"]["AcceleratorPedal"])
        ret.gasPressed = gas > 0.5

        ret.cruiseState.available = lkas_isMainSwOn and lkas_config_isAccOn and lkas_hud_AccOn1
        ret.cruiseState.enabled = self.acc_state in (3, 5)
        ret.cruiseState.standstill = ret.standstill
        ret.cruiseState.speed = cp_cam.vl["ACC_HUD_ADAS"]["SetSpeed"] * CV.KPH_TO_MS
        #Todo: some firmware have these fields asserted.
        ret.steerFaultTemporary = bool((self.acc_state == 7) or self.eps_warning)
        #ret.steerFaultTemporary = bool(self.acc_state == 7)

        self.acc_active_last = ret.cruiseState.enabled

        self.mpc_laks_output = cp_cam.vl["ACC_MPC_STATE"]["LKAS_Output"] #use to fool mpc
        self.mpc_laks_reqprepare = cp_cam.vl["ACC_MPC_STATE"]["LKAS_ReqPrepare"] != 0 #use to fool mpc
        self.mpc_laks_active = cp_cam.vl["ACC_MPC_STATE"]["LKAS_Active"] != 0 #use to fool mpc

        self.acc_hud_adas_counter = cp_cam.vl["ACC_HUD_ADAS"]["Counter"]
        self.acc_mpc_state_counter = cp_cam.vl["ACC_MPC_STATE"]["Counter"]
        self.acc_cmd_counter = cp_cam.vl["ACC_CMD"]["Counter"]

        self.cam_lkas = copy.copy(cp_cam.vl["ACC_MPC_STATE"])
        self.cam_adas = copy.copy(cp_cam.vl["ACC_HUD_ADAS"])
        self.cam_acc = copy.copy(cp_cam.vl["ACC_CMD"])
        if self.seal_angle:
            self.esc_eps_seal = copy.copy(cp.vl["ACC_EPS_STATE_SEAL"])
            self.cam_lkas_seal = copy.copy(cp_cam.vl["ACC_MPC_STATE_SEAL"])
        else:
            self.esc_eps = copy.copy(cp.vl["ACC_EPS_STATE"])

        if BYD_RADAR:
            mrr_id = int(cp_cam.vl["RADAR_MRR"]["TargetID"])

            if mrr_id == 2: #1:left, 2:front, 3:right
                if bool(cp_cam.vl["RADAR_MRR"]["IsValid"]):
                    raw_dist = int(cp_cam.vl["RADAR_MRR"]["LongDist"])
                    # 增加距离滤波，避免异常值导致误判
                    if 3 < raw_dist < 200:
                        self.mrr_leading_dist = raw_dist
                else:
                    self.mrr_leading_dist = 199

        ret.steerFaultPermanent = bool(cp.vl["ACC_EPS_STATE_SEAL"]["TorqueFailed"]) if self.seal_angle else bool(cp.vl["ACC_EPS_STATE"]["TorqueFailed"])

        # if self.setTimeDelay == 0:
        #     if not system_time_valid():
        #         yyyy = int(cp.vl["DATETIME"]["YY"] + 2000)
        #         MM = int(cp.vl["DATETIME"]["MM"])
        #         DD = int(cp.vl["DATETIME"]["DD"])
        #         hh = int(cp.vl["DATETIME"]["hh"])
        #         mm = int(cp.vl["DATETIME"]["mm"])
        #         ss = int(cp.vl["DATETIME"]["ss"])
        #         china_time = datetime(yyyy,MM,DD,hh,mm,ss)
        #         china_utc_offset = timedelta(hours=8)
        #         utc_time = china_time - china_utc_offset
        #         cloudlog.debug(f"Setting time to {utc_time}")
        #         try:
        #             subprocess.run(f"TZ=UTC date -s '{utc_time}'", shell=True, check=True)
        #         except subprocess.CalledProcessError:
        #             cloudlog.exception("timed.failed_setting_time")
        # else:
        #     self.setTimeDelay = self.setTimeDelay - 1

        ret.buttonEvents = [
            *create_button_events(self.btn_acc_cancel, prev_btn_acc_cancel, {1: ButtonType.cancel}),
            *create_button_events(self.btn_acc_set_reset, prev_btn_acc_set_reset, {1: ButtonType.decelCruise, 3: ButtonType.accelCruise}),
            *create_button_events(self.btn_acc_dist_inc, prev_btn_acc_dist_inc, {1: ButtonType.gapAdjustCruise}),
            *create_button_events(self.btn_acc_dist_dec, prev_btn_acc_dist_dec, {1: ButtonType.gapAdjustCruise}),
        ]

        return ret, ret_sp

    def _update_qin(self, cp, cp_cam) -> tuple[structs.CarState, structs.CarStateSP]:
        """Qin PLUS DM-i state decoded from the verified 0xEA/0xEB topology."""
        ret = structs.CarState()
        ret_sp = structs.CarStateSP()

        # The road-proven C2/Destroyer DBC identifies 0xEA bit 0 as
        # LKSPrepare, not LKAS_NOT_ACTIVE. 00 is therefore a valid idle state;
        # only Prepare+Active together is a contradictory state.
        lkas_prepare_bit = bool(cp.vl["STEERING_TORQUE"]["LKAS_PREPARE"])
        lkas_active_bit = bool(cp.vl["STEERING_TORQUE"]["LKAS_ACTIVE"])
        torque_failed = bool(cp.vl["STEERING_TORQUE"]["TORQUE_FAILED"])
        wait_init = bool(cp.vl["STEERING_TORQUE"]["WAIT_INIT"])
        state_conflict = lkas_prepare_bit and lkas_active_bit

        # Use the verified vehicle-speed frame for standstill. Do this before
        # classifying TORQUE_FAILED so a stop/initialisation transition cannot
        # latch a process-lifetime fault.
        ret.vEgoRaw = cp.vl["ESC"]["VEHICLE_SPEED"] * CV.KPH_TO_MS
        ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
        ret.standstill = ret.vEgoRaw < 0.1

        if torque_failed and not ret.standstill and not wait_init:
            self.qin_torque_failed_frames = min(
                self.qin_torque_failed_frames + 1,
                QIN_TORQUE_FAILED_PERMANENT_FRAMES,
            )
        else:
            self.qin_torque_failed_frames = 0

        torque_failed_permanent = (
            self.qin_torque_failed_frames >= QIN_TORQUE_FAILED_PERMANENT_FRAMES
        )
        self.lkas_prepare = lkas_prepare_bit
        self.lkas_wait_init = wait_init
        self.qin_torque_failed_raw = torque_failed
        self.lkas_blocked = bool(state_conflict or torque_failed)
        self.lkas_active = bool(
            lkas_active_bit and not lkas_prepare_bit and not torque_failed and not wait_init
        )


        self.driver_torque = cp.vl["STEERING_TORQUE"]["DRIVER_TORQUE"]
        self.output_torque = cp.vl["STEERING_TORQUE"]["OUTPUT_TORQUE"]
        ret.steeringTorque = self.driver_torque
        ret.steeringTorqueEps = self.output_torque
        # Idle (00), Prepare (10) and WAIT_INIT are recoverable EPS states.
        # A contradictory Prepare+Active state or a non-persistent torque fault
        # suspends lateral control without forcing a process restart.
        ret.steerFaultTemporary = bool(
            state_conflict or (torque_failed and not torque_failed_permanent)
        )
        ret.steerFaultPermanent = bool(torque_failed_permanent)
        ret.steeringAngleDeg = cp.vl["STEER_MODULE_2"]["STEER_ANGLE_2"]
        if self.qin_angle_initialized:
            steering_rate_deg = float(np.clip(
                (ret.steeringAngleDeg - self.prev_angle) * QIN_STEERING_RATE_HZ,
                -QIN_STEERING_RATE_MAX_DEG,
                QIN_STEERING_RATE_MAX_DEG,
            ))
        else:
            # Avoid publishing a false spike from the zero-valued startup seed.
            steering_rate_deg = 0.0
            self.qin_angle_initialized = True
        ret.steeringRateDeg = steering_rate_deg
        self.steeringRateDegAbs = abs(steering_rate_deg)
        self.prev_angle = ret.steeringAngleDeg
        ret.steeringPressed = self.update_steering_pressed(
            abs(self.driver_torque) > QinControllerParams.STEER_DRIVER_ALLOWANCE, 3)

        hud = cp_cam.vl["LKAS_HUD_ADAS"]
        self.hma = hud["HMA"]
        self.lss_state = hud["LSS_STATE"]
        self.lkas_x02_1 = hud["LKAS_X02_1"]
        self.lkas_x05_1 = hud["LKAS_X05_1"]
        self.lkas_x08_1 = hud["LKAS_X08_1"]
        self.lkas_x08_2 = hud["LKAS_X08_2"]
        self.lkas_x02_2 = hud["LKAS_X02_2"]
        self.lkas_x02_3 = hud["LKAS_X02_3"]
        self.lkas_x08_3 = hud["LKAS_X08_3"]
        self.lkas_x04_1 = hud["LKAS_X04_1"]
        self.lka_on = bool(hud["STEER_ACTIVE_ACTIVE_LOW"])

        # TSR 限速：0x316 byte5 = raw，编码 raw*5-5 = km/h（对应汉 DBC 的
        # TrafficSignRecognition_Result，raw=7→30、raw=13→60、raw=0→无标志）。
        # raw 由 interface.update 从原始 CAN 帧提取后存入 self._tsr_raw。
        tsr_raw = getattr(self, "_tsr_raw", 0)
        tsr_kph = tsr_raw * 5 - 5
        ret_sp.speedLimit = tsr_kph * CV.KPH_TO_MS if tsr_kph > 0 else 0.0

        ret.wheelSpeeds.fl = cp.vl["WHEEL_SPEED"]["WHEEL_SPEED_FL"] * CV.KPH_TO_MS
        ret.wheelSpeeds.fr = cp.vl["WHEEL_SPEED"]["WHEEL_SPEED_FR"] * CV.KPH_TO_MS
        ret.wheelSpeeds.rl = cp.vl["WHEEL_SPEED"]["WHEEL_SPEED_BL"] * CV.KPH_TO_MS
        ret.wheelSpeeds.rr = cp.vl["WHEEL_SPEED"]["WHEEL_SPEED_BR"] * CV.KPH_TO_MS
        self.yaw_rate = float(cp.vl["YAW_RATE"]["YawRate"] - cp.vl["YAW_RATE"]["YawRateOffset"])
        self.ax = float(cp.vl["AXAY"]["Ax"] - cp.vl["AXAY"]["AxOffset"])
        self.ay = float(cp.vl["AXAY"]["Ay"] - cp.vl["AXAY"]["AyOffset"])
        ret.yawRate = self.yaw_rate

        gas = cp.vl["PEDAL"]["GAS_PEDAL"]
        ret.gasPressed = gas > 1.0
        brake = cp.vl["PEDAL"]["BRAKE_PEDAL"]
        ret.brakePressed = bool(cp.vl["DRIVE_STATE"]["BRAKE_PRESSED"]) or brake > 1.0
        ret.brakeHoldActive = bool(cp.vl["BRAKE_APPLIED"]["BRAKE_HOLD_ACTIVE"])
        ret.parkingBrake = bool(cp.vl["EPB"]["EPB_ACTIVE"])

        can_gear = int(cp.vl["DRIVE_STATE"]["GEAR"])
        ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))
        ret.leftBlinker = bool(cp.vl["STALKS"]["LEFT_BLINKER"])
        ret.rightBlinker = bool(cp.vl["STALKS"]["RIGHT_BLINKER"])
        ret.genericToggle = bool(cp.vl["STALKS"]["GENERIC_TOGGLE"])

        if self.CP.flags & BydFlags.ENABLE_BSM:
            ret.leftBlindspot = bool(cp.vl["BSM"]["LEFT_APPROACH"])
            ret.rightBlindspot = bool(cp.vl["BSM"]["RIGHT_APPROACH"])

        cluster = cp.vl["METER_CLUSTER"]
        ret.seatbeltUnlatched = cluster["SEATBELT_DRIVER"] == 0
        ret.doorOpen = any((cluster["FRONT_LEFT_DOOR"], cluster["FRONT_RIGHT_DOOR"],
                            cluster["BACK_LEFT_DOOR"], cluster["BACK_RIGHT_DOOR"]))

        acc_hud = cp_cam.vl["ACC_HUD_ADAS"]
        raw_cruise_available = bool(acc_hud["ACC_ON1"] or acc_hud["ACC_ON2"])
        ret.cruiseState.available = bool(
            raw_cruise_available or
            (ret.brakePressed and self.qin_cruise_available)
        )
        self.qin_cruise_available = ret.cruiseState.available
        # Treat braking as a real cruise disengagement. When the driver releases
        # the pedal while stock cruise remains selected this creates a fresh
        # rising edge, instead of leaving openpilot stuck in pedalPressed.
        raw_cruise_enabled = bool(acc_hud["ACC_CONTROLLABLE_AND_ON"])
        gas_override = bool(acc_hud["OVERRIDE"] and ret.gasPressed)
        # The stock ACC clears CONTROLLABLE while the driver overrides it with
        # the accelerator, even though ACC remains selected. Preserve the
        # lateral session only for that explicit override state. Braking still
        # creates a real disengagement and a fresh rising edge on release.
        # WB_GAS_HOLD: 踩油门(override)时原车 ACC 的 CONTROLLABLE 位会短暂清零，
        # 若直接跟随会导致定速状态抖动 -> OP 反复退出。这里在 override 期间及之后
        # 1 秒内保持 enabled，让横向会话不中断（纵向仍由原车 ACC 处理）。
        try:
          import time as _t
          _now = _t.monotonic()
          # WB_GAS_HOLD3: 只要驾驶员踩着油门就续期（不论原车 CONTROLLABLE 是否已掉）。
          # 之前写成 "raw_cruise_enabled and gasPressed"，而踩油门时 raw 恰好已经掉，
          # 条件永不成立 -> 定速状态丢失 -> OP 退出 -> 横向暂停。
          # WB_GAS_HOLD_SCOPE: 这个保持是为「原车控纵向、OP 只管横向」时防止横向会话
          # 被踩油门打断。OP 控纵向时必须严格跟随原车 CONTROLLABLE 位，
          # 否则「仪表图标白 = 纵向停」会被这 2 秒保持破坏。
          if (gas_override or ret.gasPressed) and not self.CP.openpilotLongitudinalControl:
            self._wb_gas_hold_until = _now + 2.0
          _gas_hold = _now < getattr(self, "_wb_gas_hold_until", 0.0)
        except Exception:
          _gas_hold = False

        ret.cruiseState.enabled = bool(
            (raw_cruise_enabled or ((gas_override or _gas_hold) and ret.cruiseState.available))
            and not ret.brakePressed
        )
        ret.cruiseState.speedCluster = max(float(acc_hud["SET_SPEED"]), 30.0) * CV.KPH_TO_MS if ret.cruiseState.available else 0.0
        ret.cruiseState.speed = ret.cruiseState.speedCluster
        # WB_QIN_SNG: cruiseState.standstill 的原义是「原车 ACC 进入 standstill 保持、
        # 等待 RES 恢复」。秦的原车 ACC 没有这个能力（实测 5 分钟内 STANDSTILL_STATE
        # 全程为 0，车速降到 1.4m/s 时直接退出）。
        # 原来直接写 ret.standstill（车速为 0），会让 long_control_state 永远满足
        # cruise_standstill -> starting_condition 恒 False -> 卡死在 stopping，
        # 表现为「跟停后前车走了本车不动」。
        ret.cruiseState.standstill = bool(ret.standstill) and not self.CP.openpilotLongitudinalControl
        # WB_FOLLOW_DIST: 把原车跟车距离档位（ACC_HUD_ADAS.SET_DISTANCE）导出给 controlsd，
        # 由它换算成 OP 的纵向性格，保证「车机上设几档 = OP 跟多远」。
        self.qin_follow_distance = int(acc_hud["SET_DISTANCE"])
        self.radar_has_lead = bool(acc_hud["HAS_LEAD"])

        _raw_set = bool(acc_hud["ACC_ON2"]) and bool(acc_hud["ACC_CONTROLLABLE_AND_ON"])
        _now2 = time.monotonic()
        if _raw_set:
            self._wb_set_until = _now2 + 2.0
        self.qin_acc_set_active = _now2 < getattr(self, "_wb_set_until", 0.0)


        self.cam_lkas_alt = copy.copy(cp_cam.vl["STEERING_MODULE_LKAS"])
        self.cam_hud_msg = copy.copy(hud)
        self.cam_acc_msg = copy.copy(cp_cam.vl["ACC_CMD"])
        self.cam_aeb_msg = copy.copy(cp_cam.vl["ACC_AEB"])
        self.cam_acc_cmd = self.cam_acc_msg

        self.set_btn = cp.vl["PCM_BUTTONS"]["SET_BTN"]
        self.rst_btn = cp.vl["PCM_BUTTONS"]["RST_BTN"]
        self.acc_btn = cp.vl["PCM_BUTTONS"]["ACC_ON_BTN"]
        self.lkas_btn = cp.vl["PCM_BUTTONS"]["LKAS_ON_BTN"]
        self.inc_distance_btn = cp.vl["PCM_BUTTONS"]["INC_DISTANCE_BTN"]
        self.dec_distance_btn = cp.vl["PCM_BUTTONS"]["DEC_DISTANCE_BTN"]
        self.cancel_btn = cp.vl["PCM_BUTTONS"]["LKAS_ON_BTN"]

        # ── 方向盘 ACC 摇杆 → buttonEvents（OP 纵向下调设定速度用）────────
        # 0x3B0 PCM_BUTTONS 是摇杆式编码，不是两个独立按钮：
        #   SET_BTN (bit3) = 摇杆按下
        #   RST_BTN (bit4) = 方向位：1 = 减速(−)，0 = 加速(+)
        # 实车标定（2026-11-25）：按 − 得 0x1c（bit3+bit4），按 + 得 0x0c（仅 bit3）。
        # 映射成 create_button_events 的数值：1 = decelCruise，3 = accelCruise。
        # WB_CANCEL_PAUSE: 取消键 = LKAS_ON_BTN 位(bit6)。实测按下后原车 ACC 会掉出。
        # 只把它当作「纵向暂停」的开关，不放进 buttonEvents，
        # 否则会触发 buttonCancel 事件让 OP 整体退出。
        _prev_cancel = getattr(self, "_wb_cancel_prev", False)
        self.qin_long_pause_edge = bool(self.cancel_btn and not _prev_cancel)
        self._wb_cancel_prev = bool(self.cancel_btn)

        prev_btn_code = self.qin_btn_code
        if self.set_btn:
            self.qin_btn_code = 1 if self.rst_btn else 3
        else:
            self.qin_btn_code = 0
        ret.buttonEvents = [
            *create_button_events(self.qin_btn_code, prev_btn_code,
                                  {1: ButtonType.decelCruise, 3: ButtonType.accelCruise}),
        ]

        self.out = ret
        return ret, ret_sp


    @staticmethod
    def get_can_parsers(CP, CP_SP):
        if CP.carFingerprint in PLATFORM_QIN_PLUS_DMI:
            pt_messages = [
                ("DRIVE_STATE", 50), ("PCM_BUTTONS", 20), ("WHEEL_SPEED", 50),
                ("ESC", 50), ("METER_CLUSTER", 20), ("PEDAL", 50), ("EPB", 1),
                ("BRAKE_APPLIED", 50), ("STEER_MODULE_2", 100),
                ("STEERING_TORQUE", 50), ("STALKS", 20),
                ("YAW_RATE", 50), ("AXAY", 50),
            ]
            if CP.flags & BydFlags.ENABLE_BSM:
                pt_messages.append(("BSM", 20))
            cam_messages = [
                ("STEERING_MODULE_LKAS", 50), ("LKAS_HUD_ADAS", 50),
                ("ACC_HUD_ADAS", 50), ("ACC_CMD", 50), ("ACC_AEB", 50),
            ]
            return {
                Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus.ESC),
                Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.cam], cam_messages, CanBus.MPC),
            }

        pt_messages = [
            # sig_address, frequency
            ("EPS", 100),
            ("CARSPEED", 50),
            ("PEDAL", 50),
            ("EPB", 1),
            ("ACC_EPS_STATE_SEAL", 50) if CP.carFingerprint in PLATFORM_SEAL_ANGLE else ("ACC_EPS_STATE", 50),
            ("DRIVE_STATE", 50),
            ("STALKS", 1),
            ("BCM", 1),
            ("PCM_BUTTONS", 20),
            ("DATETIME", 2),
            ("YAW_RATE", 50),
            ("AXAY", 50),
            ("BELT", 20),
        ]

        if CP.flags & BydFlags.ENABLE_BSM:
            pt_messages.append(("BSD_RADAR", 20))

        cam_messages = [
            ("ACC_HUD_ADAS", 50),
            ("ACC_CMD", 50),
            ("ACC_MPC_STATE", 50),
        ]
        if CP.carFingerprint in PLATFORM_SEAL_ANGLE:
            cam_messages.append(("ACC_MPC_STATE_SEAL", 50))
        if BYD_RADAR:
            cam_messages.append(("RADAR_MRR", 60))

        return {
            Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus.ESC),
            Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus.MPC),
        }
