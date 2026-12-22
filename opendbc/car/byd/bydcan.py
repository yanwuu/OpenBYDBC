import numpy as np
from opendbc.car import structs
from opendbc.car.byd.values import  CanBus, CarControllerParams

GearShifter = structs.CarState.GearShifter
VisualAlert = structs.CarControl.HUDControl.VisualAlert

def byd_checksum(address: int, sig, d: bytearray) -> int:
    # Upstream SP1 (byd_atto3.dbc) checksum hook required by opendbc/can/dbc.py
    return (~sum(d[:7])) & 0xFF

def byd_qzj05_checksum(byte_key, dat):
    first_bytes_sum = sum(byte >> 4 for byte in dat)
    second_bytes_sum = sum(byte & 0xF for byte in dat)
    remainder = second_bytes_sum >> 4
    second_bytes_sum += byte_key >> 4
    first_bytes_sum += byte_key & 0xF
    first_part = ((-first_bytes_sum + 0x9) & 0xF)
    second_part = ((-second_bytes_sum + 0x9) & 0xF)
    return (((first_part + (-remainder + 5)) << 4) + second_part) & 0xFF

# MPC -> Panda -> EPS
def create_steering_control(packer, CP, cam_msg: dict, req_torque, req_prepare, active, hud_control, counter):
    values = {}
    values = {s: cam_msg[s] for s in [
        "AutoFullBeamState",
        "LeftLaneState",
        "LKAS_Config",
        "SETME2_0x1",
        "MPC_State",
        "AutoFullBeam_OnOff",
        "LKAS_Output",
        "LKAS_Active",
        "SETME3_0x0",
        "TrafficSignRecognition_OnOff",
        "SETME4_0x0",
        "SETME5_0x1",
        "RightLaneState",
        "LKAS_State",
        "TrafficSignRecognition_Result",
        "LKAS_AlarmType",
        "SETME7_0x3",
    ]}

    values["ReqHandsOnSteeringWheel"] = 0
    values["LKAS_ReqPrepare"] = req_prepare
    values["Counter"] = counter

    if active:
        mpc_state = values["MPC_State"] #2: Cancelling lkas control
        values.update({
            "LKAS_Output" : req_torque,
            "LKAS_Active" : 1,
            "LKAS_State" : 4 if (mpc_state == 2) else 2,
            "LeftLaneState":  3 if hud_control.leftLaneDepart  else int(hud_control.leftLaneVisible) + 1,
            "RightLaneState": 3 if hud_control.rightLaneDepart else int(hud_control.rightLaneVisible) + 1,
        })
    else: # Note: This disables the stock AEB feature: turn steering wheel while close impacting obstacles in front.
        values.update({
            "LKAS_Output" : 0,
            "LKAS_Active" : 0,
        })

    data = packer.make_can_msg("ACC_MPC_STATE", CanBus.ESC, values)[1]
    values["CheckSum"] = byd_qzj05_checksum(0xAF, data)
    return packer.make_can_msg("ACC_MPC_STATE", CanBus.ESC, values)

# op long control
def acc_cmd(packer, CP, cam_msg: dict, mrr_leaddist, accel, rfss, sss, longActive, counter=None):
    values = {}

    values = {s: cam_msg[s] for s in [
        "AccelCmd",
        "ComfortBandUpper",
        "ComfortBandLower",
        "JerkUpperLimit",
        "SETME1_0x1",
        "JerkLowerLimit",
        "ResumeFromStandstill",
        "StandstillState",
        "BrakeBehaviour",
        "AccReqNotStandstill",
        "AccControlActive",
        "AccOverrideOrStandstill",
        "EspBehaviour",
        "Counter",
        "SETME2_0xF",
    ]}

    jerk_base_upper = np.interp(mrr_leaddist, CarControllerParams.K_jerk_xp, CarControllerParams.K_jerk_base_upper_fp)
    jerk_base_lower = np.interp(mrr_leaddist, CarControllerParams.K_jerk_xp, CarControllerParams.K_jerk_base_lower_fp)

    if (accel < 0): #use lower factor
        jerk_upper = jerk_base_upper
        jerk_lower = jerk_base_lower + accel * CarControllerParams.K_accel_jerk_lower
    else:
        jerk_upper = jerk_base_upper + accel * CarControllerParams.K_accel_jerk_upper
        jerk_lower = jerk_base_lower

    if longActive and mrr_leaddist > 3:  # 增加最小距离检查
        values.update({
            "AccelCmd" : accel,
            "ComfortBandUpper" : 0.05 if mrr_leaddist > 50 else 0.10,
            "ComfortBandLower" : 0.05 if mrr_leaddist > 50 else 0.10,
            "JerkUpperLimit" : jerk_upper,
            "JerkLowerLimit" : jerk_lower,
            "ResumeFromStandstill" : rfss,
            "StandstillState" : sss,
        })

    if counter is not None:
        values["Counter"] = int(counter) & 0xF

    data = packer.make_can_msg("ACC_CMD", CanBus.ESC, values)[1]
    values["CheckSum"] = byd_qzj05_checksum(0xAF, data)
    return packer.make_can_msg("ACC_CMD", CanBus.ESC, values)


# send fake torque feedback from eps to trick MPC, preventing DTC, so that safety features such as AEB still working
def create_fake_318(packer, CP, esc_msg: dict, faketorque, laks_reqprepare, laks_active , enabled, counter):
    values = {}

    values = {s: esc_msg[s] for s in [
        "LKAS_Prepared",
        "CruiseActivated",
        "TorqueFailed",
        "SETME1_0x1",
        "SteerWarning",
        "SteerErrorCode",
        "MainTorque",
        "SETME3_0x1",
        "SETME4_0x3",
        "SteerDriverTorque",
        "SETME5_0xFF",
        "SETME6_0xFFF",
    ]}

    values["ReportHandsNotOnSteeringWheel"] = 0
    values["Counter"] = counter

    if enabled :
        if laks_active:
            values.update({
               "LKAS_Prepared" : 0,
               "CruiseActivated" : 1,
               "MainTorque" : faketorque,
            })
        elif laks_reqprepare:
            values.update({
                "LKAS_Prepared" : 1,
                "CruiseActivated" : 0,
                "MainTorque" : 0,
            })
        else:
            values.update({
                "LKAS_Prepared" : 0,
                "CruiseActivated" : 0,
                "MainTorque" : 0,
            })


    data = packer.make_can_msg("ACC_EPS_STATE", CanBus.MPC, values)[1]
    values["CheckSum"] = byd_qzj05_checksum(0xAF, data)
    return packer.make_can_msg("ACC_EPS_STATE", CanBus.MPC, values)


# Qin PLUS DM-i 0xEA/0xEB path -------------------------------------------------
def create_qin_steering_control(packer, steer, steer_req, raw_cnt,
                                is_standstill=False, is_eps_active=True, cam_msg=None):
    """Build Qin 0xEB using raw torque counts and the stock rolling-counter cadence."""
    if is_standstill or not is_eps_active or not steer_req:
        steer = 0
        prepare_bit, active_bit = 1, 0
    else:
        prepare_bit, active_bit = 0, 1

    cam_msg = cam_msg or {}
    values = {
        "STEER_TORQUE_OUTPUT": 0,
        "STEER_ANGLE": int(round(steer)),
        "STEER_REQ": prepare_bit,
        "STEER_REQ_ACTIVE_LOW": active_bit,
        "SET_ME_1": cam_msg.get("SET_ME_1", 0x1),
        "SET_ME_FF_1": cam_msg.get("SET_ME_FF_1", 0xFF),
        "SET_ME_FF_2": cam_msg.get("SET_ME_FF_2", 0xFF),
        "SET_ME_FF_3": cam_msg.get("SET_ME_FF_3", 0xFF),
        "SET_ME_F": cam_msg.get("SET_ME_F", 0xF),
        "COUNTER": int(raw_cnt) & 0xF,
        "CHECKSUM": 0,
    }
    data = packer.make_can_msg("STEERING_MODULE_LKAS", CanBus.ESC, values)[1]
    values["CHECKSUM"] = byd_qzj05_checksum(0xAF, data[:7])
    return packer.make_can_msg("STEERING_MODULE_LKAS", CanBus.ESC, values)


# Qin 0x316 HUD control constants (comma-standard: env-configurable, zero local filesystem hooks)
import os as _wb_os
WB_HIDE_LKA_ICON = _wb_os.getenv("BYD_QIN_HIDE_LKA_ICON", "0") in ("1", "true", "True")
WB_ZERO_CAM_LKA = _wb_os.getenv("BYD_QIN_ZERO_CAM_LKA", "0") in ("1", "true", "True")
_WB_LKA_STATE_FIELDS = ("LSS_STATE", "LKAS_X02_1", "LKAS_X02_2", "LKAS_X02_3",
                        "LKAS_X05_1", "LKAS_X08_1", "LKAS_X08_2", "LKAS_X08_3", "LKAS_X04_1")
_QIN_316_CLEAR_MASK = bytes([0x01, 0, 0, 0, 0, 0, 0, 0])
_QIN_316_ICON_MODE = int(_wb_os.getenv("BYD_QIN_ICON_MODE", "1"))
_QIN_316_GREEN_MODE = int(_wb_os.getenv("BYD_QIN_GREEN_MODE", "0"))


def _wb_lka_state(cam_msg):
  if WB_ZERO_CAM_LKA:
    return {k: 0 for k in _WB_LKA_STATE_FIELDS}
  return {k: cam_msg.get(k, 0) for k in _WB_LKA_STATE_FIELDS}


def _wb_clear_mask():
    return _QIN_316_CLEAR_MASK


def _wb_icon_mode():
    return _QIN_316_ICON_MODE


def _wb_green_mode():
    return _QIN_316_GREEN_MODE


def _wb_316_override(to_send):
    return to_send


def create_qin_hud_control(packer, enabled, lka_on, raw_cnt, hud_control=None, cam_msg=None):
    """Build Qin 0x316 while preserving camera-owned HUD fields."""
    cam_msg = cam_msg or {}
    # 修复「车道偏离 左」误报 + 恢复仪表 LKA 图标（2026-11-24 二改）：
    # byte0 bit5 / byte4 bit3,4,5 在汉 DBC(790 ACC_MPC_STATE) 语义下分别是
    # LeftLaneState 高位 / RightLaneState 高位 / LKAS_State，秦 DBC 把它们
    # 逆向命名成 STEER_ACTIVE_*。**byte0 bit5 绝不能动**，否则原车
    # LeftLaneState 1(GREEN) 会被抬成 3(RED) → 仪表误报「车道偏离 左」。
    # 图标改由 byte4 的激活位点亮，由常量/环境变量 BYD_QIN_ICON_MODE 决定。
    mode = _wb_icon_mode()
    gmode = _wb_green_mode()
    _lka = _wb_lka_state(cam_msg)
    _lss = _lka["LSS_STATE"]
    st = 0 if WB_HIDE_LKA_ICON else int(bool(enabled))
    # WB_316_B4_3: cam_msg 来自 bus2 的 0x316，而这帧正是我们自己发出去的（自反馈），
    # 任何一次读成 0 都会被永久固定为 0。实测原车该位恒为 1（01 40 ff 5f 91 ...），
    # 被抹掉后 EPS 判 TORQUE_FAILED，OUTPUT_TORQUE=0，横向彻底失效。
    # 因此非注入模式下强制置 1，与原车完全一致。
    # WB_LDW_OFF: 右线高位（RightLaneState bit1）改为与左线(TEER_ACTIVE_1_1)完全
    # 相同的处理方式——不自己写值，照抄原车摄像头送来的值。
    # 左边当初就是这样修好「偏离左」的，右边用同一套逻辑。
    # WB_LANE_PASS: 车道线颜色不干预，如实透传摄像头（用户 2026-11-25 定稿）。
    b4_3 = cam_msg.get("STEER_ACTIVE_1_3", 0)
    # WB_LDW_OFF: 恒 1，与原车 0x90 一致，EPS 靠这一位判定 LKAS 就绪。
    # 透传 cam_msg 会因自反馈被固化成 0（0x81 报 TORQUE_FAILED 的真因）。
    # WB_LKA_ICON_REAL: byte4 bit4 = LKAS_State，高有效。实车抓包：
    #   原车未激活 01 40 ff 5f 80，激活 01 40 ff 5f 90。
    # 历史“原车恒 1、清 0 会 TORQUE_FAILED”来自自反馈误判（OP 发 90 又读回 90）。
    # 现只在真正发力矩(torque_allowed)时置 1，未激活严格等于原车 0x80。
    b4_4 = st
    # WB_ICON_GREEN: byte4 bit5 = 仪表 LKA 图标，也是绿色判据。
    # 未激活必须恒 0 —— 透传摄像头会让 bit5 随车道线抖动，图标白绿乱跳。
    # 实车确认：未激活 0x80 不亮；发力矩时 0xB0/0xB1 稳定绿。
    b4_5 = st
    # WB_GREEN: 预留实验位（LSS_STATE / active-low 语义），默认全关
    if enabled:
        if gmode in (2, 3):
            _lss = 2
        if gmode == 4:
            b4_4 = 0
    # WB_LDW_OFF: LeftLaneState 高位固定 0（原车真实帧 byte0=0x01，bit5 本就为 0）。
    b0_5 = st if mode == 4 else 0
    values = {
        "HMA": cam_msg.get("HMA", 0),
        "STEER_ACTIVE_1_1": b0_5,
        "LSS_STATE": _lss,
        "LKAS_X02_1": _lka["LKAS_X02_1"],
        "HAND_WARNING": 0,
        "LKAS_X05_1": _lka["LKAS_X05_1"],
        "LKAS_X08_1": _lka["LKAS_X08_1"],
        "LKAS_X08_2": _lka["LKAS_X08_2"],
        "LKAS_X02_2": _lka["LKAS_X02_2"],
        # RightLaneState 低位（byte4 bit2）。秦 DBC 原本没有这个信号，
        # packer 会把该位恒写 0，导致原车右线 GREEN(1) 被丢成 GRAY(0)。
        # 2026-11-24 已在 byd_qzj05.dbc 补 SG_ LANE_RL_LSB : 34|1@1+。
        "LANE_RL_LSB": cam_msg.get("LANE_RL_LSB", 0),
        "STEER_ACTIVE_1_3": b4_3,
        "STEER_ACTIVE_ACTIVE_LOW": b4_4,
        "STEER_ACTIVE_1_2": b4_5,
        "LKAS_X02_3": _lka["LKAS_X02_3"],
        "LKAS_X08_3": _lka["LKAS_X08_3"],
        "LKAS_X04_1": _lka["LKAS_X04_1"],
        "COUNTER": int(raw_cnt) & 0xF,
        "CHECKSUM": 0,
    }
    data = packer.make_can_msg("LKAS_HUD_ADAS", CanBus.ESC, values)[1]
    values["CHECKSUM"] = byd_qzj05_checksum(0xAF, data[:7])
    msg = packer.make_can_msg("LKAS_HUD_ADAS", CanBus.ESC, values)

    # WB_LANE_GREEN_ALL 2026-11-28: 横向生效(torque_allowed)时，左右车道辅助线
    # 都锁 GREEN(1)，仪表两边的车道线图标变绿。
    #   LeftLaneState  = (byte0.bit5<<1)|byte0.bit4 -> bit5=0, bit4=1
    #   RightLaneState = (byte4.bit3<<1)|byte4.bit2 -> bit3=0, bit2=1
    # 未生效时严格透传摄像头值（GRAY/YELLOW），不会出现"没接管也显示绿线"。
    # byte0.bit4 被秦 DBC 误并入 HMA，signal 层写不进，故在 pack 之后按位改。
    if enabled:
        addr, d, bus = msg
        z = bytearray(d)
        z[0] = (z[0] & ~0x20) | 0x10   # 左线 GREEN
        z[4] = (z[4] & ~0x08) | 0x04   # 右线 GREEN
        z[7] = byd_qzj05_checksum(0xAF, bytes(z[:7]))
        msg = (addr, bytes(z), bus)

    # WB_ICON_ON_ACTIVE: 未真正发力矩时发送全 0 载荷，仪表不显示 LKA 图标；
    # 横向生效时（enabled=True 即 torque_allowed）才发送正常的激活载荷。
    if not enabled:
        # 只清指定掩码位，保留 HMA / 其它 HUD 字段
        addr, d, bus = msg
        mask = _wb_clear_mask()
        z = bytearray(d)
        for i in range(6):
            z[i] = z[i] & (~mask[i] & 0xFF)
        z[6] = (z[6] & 0xF0) | 0x0F
        z[7] = byd_qzj05_checksum(0xAF, bytes(z[:7]))
        msg = (addr, bytes(z), bus)

    # mode 5：右侧车道线「视觉补全」—— 原车摄像头 RightLaneState=GRAY 时补
    # YELLOW(2)，避免仪表右线长期灰色。只把 0(GRAY) 改成 2(YELLOW)，不动
    # 已是 GREEN(1)/YELLOW(2) 的情形，绝不产生 3(RED) 偏离报警。
    # 注意：这是显示补全，不代表原车真的识别到了右车道线。
    if mode == 5:
        addr, d, bus = msg
        z = bytearray(d)
        if ((z[4] >> 2) & 3) == 0:
            z[4] |= 0x08
            z[7] = byd_qzj05_checksum(0xAF, bytes(z[:7]))
            msg = (addr, bytes(z), bus)

    return _wb_316_override(msg)


def create_qin_acc_command(packer, accel, standstill_state, standstill_resume,
                           counter, cam_acc_msg=None, braking_comfort_mode=False):
    """Build Qin 0x32E. Called only while OP longitudinal control is active."""
    if not braking_comfort_mode:
        jerk_upper, jerk_lower = 4.0, -4.0
        cb_upper, cb_lower = 0.10, -0.10
    else:
        jerk_upper = float(np.interp(accel, [-3.0, -0.08], [4.0, 0.2]))
        jerk_lower = float(np.interp(accel, [-3.0, -0.08], [-4.0, -0.4]))
        cb_upper, cb_lower = 0.05, -0.05

    values = {
        "ACCEL_CMD": float(accel),
        "ComfortBandUpper": cb_upper,
        "ComfortBandLower": cb_lower,
        "JerkUpperLimit": jerk_upper,
        "SET_ME_1": 1,
        "JerkLowerLimit": jerk_lower,
        "STANDSTILL_RESUME": int(bool(standstill_resume)),
        "STANDSTILL_STATE": int(bool(standstill_state)),
        "BRAKE_BEHAVIOR": 0,
        "ACC_REQ_NOT_STANDSTILL": int(not standstill_state),
        "ACC_CONTROLLABLE_AND_ON": 1,
        "ACC_OVERRIDE_OR_STANDSTILL": int(bool(standstill_state)),
        "ESP_BEHAVIOR": 3,
        "COUNTER": int(counter) & 0xF,
        "SET_ME_XF": 0xF,
        "CHECKSUM": 0,
    }
    data = packer.make_can_msg("ACC_CMD", CanBus.ESC, values)[1]
    values["CHECKSUM"] = byd_qzj05_checksum(0xAF, data[:7])
    return packer.make_can_msg("ACC_CMD", CanBus.ESC, values)

# Platform C (0x1E2 / 0x1FC Angle Control - Plaintext Open-Source Rewrite) -----
def create_angle_control(packer, CP, cam_msg: dict, req_angle, max_torque_nm, active, req_prepare, counter):
    """Build plaintext 0x1E2 (ACC_MPC_STATE_SEAL) angle steering command."""
    cam_msg = cam_msg or {}
    values = {
        "MaxTorqueUpper": float(max_torque_nm) if active else float(cam_msg.get("MaxTorqueUpper", 0.0)),
        "MaxTorqueLower": -float(max_torque_nm) if active else float(cam_msg.get("MaxTorqueLower", 0.0)),
        "LKAS_ReqPrepare": 0 if active else int(bool(req_prepare)),
        "LKAS_Active": int(bool(active)),
        "SETME1_0x1": cam_msg.get("SETME1_0x1", 1),
        "SteerAngleCmd": float(req_angle) if active else 0.0,
        "SETME2": cam_msg.get("SETME2", 0),
        "SETME3": cam_msg.get("SETME3", 0),
        "Counter": int(counter) & 0xF,
        "CheckSum": 0,
    }
    data = packer.make_can_msg("ACC_MPC_STATE_SEAL", CanBus.ESC, values)[1]
    values["CheckSum"] = byd_qzj05_checksum(0xAF, data[:7])
    return packer.make_can_msg("ACC_MPC_STATE_SEAL", CanBus.ESC, values)


def create_fake_1fc(packer, CP, esc_msg: dict, fake_torque, lkas_req_prepare, lkas_active, enabled, counter):
    """Send plaintext 0x1FC (ACC_EPS_STATE_SEAL) back to MPC to prevent DTCs while preserving AEB."""
    esc_msg = esc_msg or {}
    values = {
        "EPS_State": esc_msg.get("EPS_State", 0),
        "TorqueFailed": esc_msg.get("TorqueFailed", 0),
        "SETME1_0x1": esc_msg.get("SETME1_0x1", 1),
        "SteerDriverTorque": esc_msg.get("SteerDriverTorque", 0),
        "SteerAngle": esc_msg.get("SteerAngle", 0.0),
        "MainTorque": esc_msg.get("MainTorque", 0),
        "SteerWarning": esc_msg.get("SteerWarning", 0),
        "ReportHandsNotOnSteeringWheel": 0,
        "SteerError": esc_msg.get("SteerError", 0),
        "SETME2": esc_msg.get("SETME2", 0),
        "DriverOverrideLevel": esc_msg.get("DriverOverrideLevel", 0),
        "Counter": int(counter) & 0xF,
        "CheckSum": 0,
    }
    if enabled:
        driver_override = (values["EPS_State"] == 3) or bool(values["TorqueFailed"])
        if driver_override:
            values.update({"EPS_State": 3, "MainTorque": 0})
        elif lkas_active:
            values.update({"EPS_State": 2, "MainTorque": fake_torque})
        elif lkas_req_prepare:
            values.update({"EPS_State": 1, "MainTorque": 0})
        else:
            values.update({"EPS_State": 0, "MainTorque": 0})

    data = packer.make_can_msg("ACC_EPS_STATE_SEAL", CanBus.MPC, values)[1]
    values["CheckSum"] = byd_qzj05_checksum(0xAF, data[:7])
    return packer.make_can_msg("ACC_EPS_STATE_SEAL", CanBus.MPC, values)
