import numpy as np
import math
import time
import os
from opendbc.can.packer import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.byd import bydcan
from opendbc.car.byd.values import CarControllerParams, AngleControllerParams, QinControllerParams, BydFlags, PLATFORM_QIN_PLUS_DMI, PLATFORM_SEAL_ANGLE

VisualAlert = structs.CarControl.HUDControl.VisualAlert
ButtonType = structs.CarState.ButtonEvent.Type
LongCtrlState = structs.CarControl.Actuators.LongControlState

QIN_LKAS_GUARD_VERSION = "QIN_CPV8_C2_RECOVERY_R1_20261009"

QIN_GUARD_NORMAL = 0
QIN_GUARD_SUSPEND = 1
QIN_GUARD_PERMANENT = 2

QIN_OBJ_NONE = 0
QIN_OBJ_STATE = 1
QIN_OBJ_HOST_TEMP = 2
QIN_OBJ_PERMANENT = 3

QIN_GUARD_SUSPEND_HOLD = 3.0
QIN_GUARD_CLEAR_HOLD = 0.8
# Qin 0xEA/0xEB speed-gate & EPS awake-hold constants (env-configurable, zero local filesystem hooks)
QIN_LKAS_RESUME_DELAY_S = float(os.getenv("BYD_QIN_LKAS_RESUME_DELAY_S", "0.0"))
QIN_LKAS_MIN_SPEED = float(os.getenv("BYD_QIN_LKAS_MIN_SPEED", "5.5"))
QIN_LKAS_KEEP_SPEED = 2.0
QIN_EPS_AWAKE_HOLD_S = float(os.getenv("BYD_QIN_EPS_AWAKE_HOLD_S", "1.5"))
QIN_LKAS_FALLBACK_SPEED = float(os.getenv("BYD_QIN_LKAS_FALLBACK_SPEED", "5.0"))
EPS_KEEP_AWAKE = 1 if os.getenv("BYD_QIN_EPS_KEEP_AWAKE", "0") in ("1", "true", "True") else 0
# 回差必须小于进入门槛，否则门槛被调低后迟滞逻辑失效（KEEP > MIN 时每帧都在抖）
QIN_LKAS_KEEP_SPEED = min(QIN_LKAS_KEEP_SPEED, max(0.3, QIN_LKAS_MIN_SPEED - 0.5))

class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.qin_alt = CP.carFingerprint in PLATFORM_QIN_PLUS_DMI
    self.seal_angle = CP.carFingerprint in PLATFORM_SEAL_ANGLE
    self.apply_angle_last = 0.0
    self.prev_angle_lat_active = False
    self.angle_driver_override = False
    self.angle_override_enter_frames = 0
    self.angle_override_exit_frames = 0
    self.read_only = os.getenv("BYD_READ_ONLY", "0") in ("1", "true", "True")
    import openpilot.cereal.messaging as messaging
    self.sm = messaging.SubMaster(['radarState', 'modelV2', 'longitudinalPlan'])
    self.frame = 0
    self.last_steer_frame = 0
    self.last_acc_frame = 0
    self.qin_lkas_counter = 0
    self.qin_hud_counter = 0

    self.apply_torque_last = 0

    self.mpc_lkas_counter = 0
    self.mpc_acc_counter = 0
    self.eps_fake318_counter = 0

    self.lkas_req_prepare = 0
    self.lkas_active = 0
    self.lat_safeoff = 0

    self.steer_softstart_limit = 0
    self.steerRateLimActive = False
    self.steerRateLim = 1.0

    self.first_start = True
    self.rfss = 0 # resume from stand still
    self.sss = 0 #stand still state

    self.apply_accel_last = 0
    self.qin_acc_counter = 0
    self.qin_braking_comfort_mode = False
    self.qin_last_mpc_accel = 0.0
    self.qin_last_final_accel = 0.0
    self.qin_standstill_state = False

    # Qin 0xEA EPS objection guard. Transient stop/initialisation states are
    # recoverable; only CarState's debounced moving TORQUE_FAILED is permanent.
    self.qin_guard_state = QIN_GUARD_NORMAL
    self.qin_guard_reason = QIN_OBJ_NONE
    self.qin_guard_suspend_nanos = 0
    self.qin_guard_clean_nanos = 0
    self.qin_guard_events = []
    self.qin_last_objection = QIN_OBJ_NONE
    self.qin_permanent_fault_latched = False
    self.qin_eps_active_frames = 0
    self.qin_lkas_speed_ok = False
    self.qin_moving_since_nanos = 0
    self.qin_awake_since_nanos = 0

  def update(self, CC, CC_SP, CS, now_nanos):
    if self.qin_alt:
      return self._update_qin(CC, CC_SP, CS, now_nanos)
    if self.seal_angle:
      return self._update_angle(CC, CC_SP, CS, now_nanos)

    can_sends = []

    # 横向控制部分 - 保持原有逻辑
    if (self.frame - self.last_steer_frame) >= CarControllerParams.STEER_STEP:
      if self.first_start:
        self.mpc_lkas_counter = int(CS.acc_mpc_state_counter + 1) & 0xF
        self.mpc_acc_counter = int(CS.acc_cmd_counter + 1) & 0xF
        self.eps_fake318_counter = int(CS.eps_state_counter + 1) & 0xF
        self.first_start = False

      apply_torque = 0

      if CC.latActive:
        if self.lkas_active:
          steer_desire = CC.actuators.torque

          if CarControllerParams.USE_STEERING_SPEED_LIMITER:
            rate_limit = np.interp(CS.out.vEgo, [8.3, 27.8], [180, 150])
            delta_rate = CS.steeringRateDegAbs - rate_limit

            if delta_rate < 0:
              self.steerRateLim -= 0.005 * delta_rate
              if delta_rate < -0.05:
                self.steerRateLimActive = False
              if self.steerRateLim > 1.0:
                self.steerRateLim = 1.0
                self.steerRateLimActive = False
            else:
              if self.steerRateLimActive:
                self.steerRateLim -= 0.005 * delta_rate
              else:
                self.steerRateLim = abs(steer_desire)
                self.steerRateLimActive = True
              if self.steerRateLim < 0:
                self.steerRateLim = 0

            new_steer_pu = np.clip(steer_desire, -self.steerRateLim, self.steerRateLim)
          else:
            new_steer_pu = steer_desire

          new_steer = int(round(new_steer_pu * CarControllerParams.STEER_MAX))

          if self.steer_softstart_limit < CarControllerParams.STEER_MAX:
            self.steer_softstart_limit = self.steer_softstart_limit + CarControllerParams.STEER_SOFTSTART_STEP
            new_steer = np.clip(new_steer, -self.steer_softstart_limit, self.steer_softstart_limit)

          apply_torque = apply_driver_steer_torque_limits(new_steer, self.apply_torque_last,
                                                          CS.out.steeringTorque, CarControllerParams)
        else:
          if CS.lkas_prepared:
            self.lkas_active = 1.0
            self.steerRateLimActive = False
            self.steerRateLim = 1.0
            self.lkas_req_prepare = 0
            self.steer_softstart_limit = 0
            self.lat_safeoff = 1
          else:
            self.lkas_req_prepare = 1

      elif self.lat_safeoff:
        if self.apply_torque_last == 0:
          self.lat_safeoff = 0
        apply_torque = apply_driver_steer_torque_limits(0, self.apply_torque_last,
                                                          CS.out.steeringTorque, CarControllerParams)
      else:
        self.lkas_req_prepare = 0
        self.steerRateLimActive = False
        self.steerRateLim = 1.0
        self.lkas_active = 0
        self.steer_softstart_limit = 0

      self.apply_torque_last = apply_torque

      self.mpc_lkas_counter = int(self.mpc_lkas_counter + 1) & 0xF
      self.eps_fake318_counter = int(self.eps_fake318_counter + 1) & 0xF
      self.last_steer_frame = self.frame

      can_sends.append(bydcan.create_steering_control(self.packer, self.CP, CS.cam_lkas,
          self.apply_torque_last, self.lkas_req_prepare, self.lkas_active, CC.hudControl, self.mpc_lkas_counter))

      can_sends.append(bydcan.create_fake_318(self.packer, self.CP, CS.esc_eps,
                                              CS.mpc_laks_output, CS.mpc_laks_reqprepare, CS.esp_lkas_CruiseActivated,
                                              True, self.eps_fake318_counter))

    # 纵向控制部分 - 信任MPC输出，只做安全限制
    if (self.frame + 1 - self.last_acc_frame) >= CarControllerParams.ACC_STEP:
      # 更新雷达数据
      self.sm.update(0)

      mpc_target_accel = CC.actuators.accel

      if CC.longActive:
        stopping = CC.actuators.longControlState == LongCtrlState.stopping
        starting = CC.actuators.longControlState == LongCtrlState.starting
        running = CC.actuators.longControlState == LongCtrlState.pid

        # 获取基本数据用于日志记录（不用于控制逻辑）
        lead_distance = getattr(CS, 'mrr_leading_dist', 199)
        v_ego = CS.out.vEgo

        # 获取雷达融合数据用于日志
        lead_speed = 0.0
        relative_speed = 0.0
        fusion_distance = 199
        data_source = "no_radar"

        if hasattr(self, 'sm') and self.sm.alive['radarState']:
            lead_one = self.sm['radarState'].leadOne
            if lead_one.status:
                lead_speed = lead_one.vLead if not math.isnan(lead_one.vLead) else 0.0
                relative_speed = lead_one.vRel if not math.isnan(lead_one.vRel) else 0.0
                fusion_distance = lead_one.dRel
                data_source = "radar"
            else:
                data_source = "no_lead"

        # 车辆特定的安全限制和平滑处理
        # 信任MPC的计算，只对极端情况进行安全限制
        if mpc_target_accel < 0:
            # 基于融合数据的动态制动缩放
            if fusion_distance < 199:
                # 距离因子：针对快速接近场景优化
                if relative_speed < -2.0 and fusion_distance < v_ego * 1.5:
                    # Emergency fast-closing: preserve 1.2x brake boost (fixes overwrite bug)
                    distance_factor = 1.0
                    speed_factor = 1.2
                    brake_scale = np.clip(distance_factor * speed_factor, 0.3, 1.2)
                else:
                    distance_factor = np.interp(fusion_distance, [5.0, 30.0], [0.8, 0.4])
                    if relative_speed < -1.0:
                        speed_factor = 1.0
                    elif relative_speed < 0:
                        speed_factor = 0.7
                    else:
                        speed_factor = 0.5
                    brake_scale = np.clip(distance_factor * speed_factor, 0.3, 0.8)
            else:
                # 无前车时大幅减少制动
                brake_scale = 0.3

            scaled_accel = mpc_target_accel * brake_scale
        else:
            # 加速指令直接使用
            scaled_accel = mpc_target_accel

        # 平滑处理 - 防止加速度突变
        if hasattr(self, 'last_final_accel'):
            # 检测MPC的极端跳跃
            if hasattr(self, 'last_mpc_accel'):
                mpc_change = abs(mpc_target_accel - self.last_mpc_accel)
                accel_change_limit = 0.1 if mpc_change > 2.0 else 0.2
            else:
                accel_change_limit = 0.25

            accel_diff = scaled_accel - self.last_final_accel
            if abs(accel_diff) > accel_change_limit:
                scaled_accel = self.last_final_accel + np.sign(accel_diff) * accel_change_limit

        self.last_mpc_accel = mpc_target_accel
        final_accel = np.clip(scaled_accel, -2.5, 1.0)  # 合理的加速度限制
        self.last_final_accel = final_accel

        # 停车状态逻辑
        if stopping and final_accel < -0.1:
          self.rfss = 0
          self.sss = CS.out.standstill
        elif starting and final_accel > 0.1 and CS.out.vEgo < 0.8:
          self.rfss = CS.out.standstill
          self.sss = 0
        elif running:
          self.rfss = 0
          self.sss = 0
      else:
        final_accel = 0
        scaled_accel = 0
        lead_speed = 0.0
        relative_speed = 0.0
        lead_distance = 199
        fusion_distance = 199
        data_source = "no_lead"
        self.sss = 0
        self.rfss = 0

      self.mpc_acc_counter = int(self.mpc_acc_counter + 1) & 0xF

      # 发送控制命令
      can_sends.append(bydcan.acc_cmd(self.packer, self.CP, CS.cam_acc,
                                     getattr(CS, 'mrr_leading_dist', 199),
                                     final_accel, self.rfss, self.sss, CC.longActive,
                                     counter=self.mpc_acc_counter))

      self.apply_accel_last = final_accel
      self.last_acc_frame = self.frame + 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / CarControllerParams.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.accel = float(self.apply_accel_last)
    new_actuators.steeringAngleDeg = float(CS.out.steeringAngleDeg)

    self.frame += 1
    return new_actuators, can_sends

  def _update_angle(self, CC, CC_SP, CS, now_nanos):
    """Platform C (0x1E2 / 0x1FC) plaintext angle steering + clean pure-OP longitudinal."""
    can_sends = []
    actuators = CC.actuators
    meas_deg = float(CS.out.steeringAngleDeg)

    # Opt-in driver-torque hard-release (BydFlags.ANGLE_DRIVER_OVERRIDE_RELEASE):
    # drop 0x1E2 active bit at 100 Hz during override so EPS never sees an even-frame gap.
    if bool(self.CP.flags & BydFlags.ANGLE_DRIVER_OVERRIDE_RELEASE):
      driver_torque = abs(float(CS.out.steeringTorque))
      if not CC.latActive:
        self.angle_driver_override = False
        self.angle_override_enter_frames = 0
        self.angle_override_exit_frames = 0
      elif self.angle_driver_override:
        if driver_torque <= AngleControllerParams.DRIVER_OVERRIDE_EXIT_TORQUE:
          self.angle_override_exit_frames += 1
          if self.angle_override_exit_frames >= AngleControllerParams.DRIVER_OVERRIDE_EXIT_FRAMES:
            self.angle_driver_override = False
            self.angle_override_exit_frames = 0
            self.angle_override_enter_frames = 0
            self.apply_angle_last = meas_deg
        else:
          self.angle_override_exit_frames = 0
      elif driver_torque >= AngleControllerParams.DRIVER_OVERRIDE_ENTER_TORQUE:
        self.angle_override_enter_frames += 1
        if self.angle_override_enter_frames >= AngleControllerParams.DRIVER_OVERRIDE_ENTER_FRAMES:
          self.angle_driver_override = True
          self.angle_override_enter_frames = 0
          self.angle_override_exit_frames = 0
      else:
        self.angle_override_enter_frames = 0
    else:
      self.angle_driver_override = False
      self.angle_override_enter_frames = 0
      self.angle_override_exit_frames = 0

    effective_lat_active = bool(CC.latActive and not self.angle_driver_override)
    if effective_lat_active and not self.prev_angle_lat_active:
      self.apply_angle_last = meas_deg
    self.prev_angle_lat_active = effective_lat_active

    steer_step_due = (self.frame - self.last_steer_frame) >= AngleControllerParams.STEER_STEP
    send_steer = steer_step_due or self.angle_driver_override
    if send_steer:
      v_ego = float(CS.out.vEgo)
      rate_up = float(np.interp(v_ego, AngleControllerParams.STEER_ANGLE_RATE_UP_BP, AngleControllerParams.STEER_ANGLE_RATE_UP_V))
      rate_dn = float(np.interp(v_ego, AngleControllerParams.STEER_ANGLE_RATE_DOWN_BP, AngleControllerParams.STEER_ANGLE_RATE_DOWN_V))
      if effective_lat_active:
        # 2 Hz 1st-order low-pass anchored to apply_angle_last + +/-10 deg measured-angle window
        rc = 1.0 / (2.0 * math.pi * AngleControllerParams.STEER_LOWPASS_HZ)
        alpha = AngleControllerParams.STEER_DT / (rc + AngleControllerParams.STEER_DT)
        after_lowpass = self.apply_angle_last + alpha * (float(actuators.steeringAngleDeg) - self.apply_angle_last)
        offset_cap = AngleControllerParams.MAX_STEER_ANGLE_OFFSET_DEG
        windowed = float(np.clip(after_lowpass, meas_deg - offset_cap, meas_deg + offset_cap))
        target_angle = float(np.clip(windowed, -AngleControllerParams.STEER_ANGLE_MAX, AngleControllerParams.STEER_ANGLE_MAX))
        delta = target_angle - self.apply_angle_last
        if abs(target_angle) >= abs(self.apply_angle_last):
          step = float(np.clip(delta, -rate_up, rate_up))
        else:
          step = float(np.clip(delta, -rate_dn, rate_dn))
        self.apply_angle_last += step
      else:
        self.apply_angle_last = meas_deg

      self.mpc_lkas_counter = (self.mpc_lkas_counter + 1) & 0xF
      self.last_steer_frame = self.frame

      can_sends.append(bydcan.create_angle_control(
        self.packer, self.CP, getattr(CS, "cam_lkas_seal", None) or {},
        self.apply_angle_last, AngleControllerParams.MAX_TORQUE_NM,
        effective_lat_active, bool(CC.enabled and not effective_lat_active), self.mpc_lkas_counter,
      ))
      if steer_step_due:
        self.eps_fake318_counter = (self.eps_fake318_counter + 1) & 0xF
        can_sends.append(bydcan.create_fake_1fc(
          self.packer, self.CP, getattr(CS, "esc_eps_seal", None) or {},
          0, bool(CC.enabled and not effective_lat_active), effective_lat_active, CC.enabled, self.eps_fake318_counter,
        ))

    if self.CP.openpilotLongitudinalControl and (self.frame + 1 - self.last_acc_frame) >= AngleControllerParams.ACC_STEP:
      apply_accel = float(np.clip(actuators.accel, AngleControllerParams.ACCEL_MIN, AngleControllerParams.ACCEL_MAX)) if CC.longActive else 0.0
      stopping = CC.longActive and (actuators.longControlState == LongCtrlState.stopping)
      self.sss = int(bool(stopping and apply_accel < -0.1 and CS.out.standstill))
      self.rfss = int(bool(CC.longActive and not stopping and apply_accel > 0.1 and CS.out.standstill))
      self.mpc_acc_counter = (self.mpc_acc_counter + 1) & 0xF
      can_sends.append(bydcan.acc_cmd(
        self.packer, self.CP, CS.cam_acc, getattr(CS, "mrr_leading_dist", 199),
        apply_accel, self.rfss, self.sss, CC.longActive, counter=self.mpc_acc_counter,
      ))
      self.apply_accel_last = apply_accel
      self.last_acc_frame = self.frame + 1

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = float(self.apply_angle_last)
    new_actuators.accel = float(self.apply_accel_last)
    self.frame += 1
    return new_actuators, can_sends

  def _smooth_qin_accel(self, accel):
    requested_accel = accel
    jump = abs(accel - self.qin_last_mpc_accel)
    limit = QinControllerParams.ACCEL_SMOOTH_TIGHT if jump > QinControllerParams.ACCEL_JUMP_THRESH else QinControllerParams.ACCEL_SMOOTH_NORMAL
    diff = accel - self.qin_last_final_accel
    if abs(diff) > limit:
      accel = self.qin_last_final_accel + np.sign(diff) * limit
    self.qin_last_mpc_accel = requested_accel
    return accel

  def _qin_eps_objection(self, CS):
    """Classify Qin EPS objections from the verified 0xEA state."""
    if self.qin_permanent_fault_latched or bool(CS.out.steerFaultPermanent):
      self.qin_permanent_fault_latched = True
      return QIN_OBJ_PERMANENT
    if bool(CS.out.steerFaultTemporary):
      return QIN_OBJ_HOST_TEMP
    if bool(getattr(CS, "lkas_blocked", False)):
      return QIN_OBJ_STATE
    return QIN_OBJ_NONE

  def _qin_enter_suspend(self, now_nanos, reason):
    t = now_nanos / 1e9
    self.qin_guard_events = [x for x in self.qin_guard_events if (t - x) < 10.0][-8:]
    self.qin_guard_events.append(t)
    self.qin_guard_reason = reason
    self.qin_guard_suspend_nanos = now_nanos
    self.qin_guard_clean_nanos = 0
    self.qin_guard_state = QIN_GUARD_PERMANENT if reason == QIN_OBJ_PERMANENT else QIN_GUARD_SUSPEND
    self.steer_softstart_limit = 0

  def _qin_suspend_hold(self):
    if self.qin_guard_state == QIN_GUARD_PERMANENT:
      return float("inf")
    # Each new objection within ten seconds extends the quiet hold, capped at 4x.
    repeats = max(0, len(self.qin_guard_events) - 1)
    return QIN_GUARD_SUSPEND_HOLD * (1 + min(repeats, 3))

  def _qin_guard_allows_control(self, CS, now_nanos):
    # The C2 EPS legitimately returns to idle/WAIT_INIT at a stop. Clear any
    # non-permanent cooldown there so the next movement can perform a fresh
    # zero-torque handshake instead of requiring a manager restart.
    if bool(CS.out.standstill) and self.qin_guard_state != QIN_GUARD_PERMANENT:
      self.qin_guard_state = QIN_GUARD_NORMAL
      self.qin_guard_reason = QIN_OBJ_NONE
      self.qin_guard_suspend_nanos = 0
      self.qin_guard_clean_nanos = 0
      self.qin_guard_events = []
      self.qin_last_objection = QIN_OBJ_NONE
      self.qin_eps_active_frames = 0
      self.steer_softstart_limit = 0
      return True

    objection = self._qin_eps_objection(CS)

    # Only the rising edge records a new event. Continuous fault frames must not
    # repeatedly extend the timer, while a real recurrence must back off.
    if objection != QIN_OBJ_NONE:
      if self.qin_last_objection == QIN_OBJ_NONE or (
        objection == QIN_OBJ_PERMANENT and self.qin_guard_state != QIN_GUARD_PERMANENT
      ):
        self._qin_enter_suspend(now_nanos, objection)
      self.qin_guard_clean_nanos = 0
    elif self.qin_guard_state == QIN_GUARD_SUSPEND:
      if self.qin_guard_clean_nanos == 0:
        self.qin_guard_clean_nanos = now_nanos
      suspend_elapsed = (now_nanos - self.qin_guard_suspend_nanos) / 1e9
      clean_elapsed = (now_nanos - self.qin_guard_clean_nanos) / 1e9
      if suspend_elapsed >= self._qin_suspend_hold() and clean_elapsed >= QIN_GUARD_CLEAR_HOLD:
        self.qin_guard_state = QIN_GUARD_NORMAL
        self.qin_guard_reason = QIN_OBJ_NONE
        self.qin_guard_clean_nanos = 0

    self.qin_last_objection = objection
    return self.qin_guard_state == QIN_GUARD_NORMAL and objection == QIN_OBJ_NONE

  def _qin_eps_torque_allowed(self, session_requested, eps_active, brake_pressed, gas_pressed=False):
    """Keep an already-confirmed lateral session alive through driver braking.

    Braking still disengages openpilot longitudinal control. It must not create
    new lateral authority: the hold is valid only when the EPS handshake was
    fully confirmed before the EPS reported inactive. Faults, standstill,
    blinker pause, and other lateral gates make control_requested false and
    immediately clear the latch.
    """
    active_confirmed = (
      self.qin_eps_active_frames >= QinControllerParams.EPS_ACTIVE_CONFIRM_FRAMES
    )
    # WB_GAS_EPS_HOLD: 踩油门时原车 EPS 会短暂报 lkas_active=0，
    # 若不保持会话就会释放再重新握手 -> 横向一踩一松反复开关。
    # 与刹车同样处理：已确认过会话则保持住。
    brake_lateral_hold = bool(
      session_requested and (brake_pressed or gas_pressed) and active_confirmed
    )

    if session_requested and eps_active:
      self.qin_eps_active_frames = min(
        self.qin_eps_active_frames + 1,
        QinControllerParams.EPS_ACTIVE_CONFIRM_FRAMES,
      )
    elif not brake_lateral_hold:
      self.qin_eps_active_frames = 0

    return bool(
      session_requested and
      self.qin_eps_active_frames >= QinControllerParams.EPS_ACTIVE_CONFIRM_FRAMES
    )

  def _update_qin(self, CC, CC_SP, CS, now_nanos):
    """Qin PLUS DM-i path ported from the road-tested cpv8 v3.2 controller.

    Host 0xEB and 0x316 frames refresh Panda's shadow cache at 50 Hz. Panda
    replaces their counters with the stock camera counters, rebuilds checksum,
    and falls back to the untouched stock frames after a 250 ms host timeout.
    """
    can_sends = []

    if self.read_only:
      self.apply_torque_last = 0
      self.apply_accel_last = 0.0
      self.steer_softstart_limit = 0
      self.qin_eps_active_frames = 0
      new_actuators = CC.actuators.as_builder()
      new_actuators.torque = 0.0
      new_actuators.torqueOutputCan = 0
      new_actuators.accel = 0.0
      new_actuators.steeringAngleDeg = float(CS.out.steeringAngleDeg)
      self.frame += 1
      return new_actuators, can_sends

    if now_nanos is None:
      now_nanos = time.monotonic_ns()

    guard_allows_control = self._qin_guard_allows_control(CS, now_nanos)

    if self.frame % QinControllerParams.STEER_STEP == 0:
      cam_lkas = getattr(CS, "cam_lkas_alt", None) or {}
      cam_hud = getattr(CS, "cam_hud_msg", None) or {}
      if self.first_start:
        self.qin_lkas_counter = int(cam_lkas.get("COUNTER", 0)) & 0xF
        self.qin_hud_counter = int(cam_hud.get("COUNTER", 0)) & 0xF
        self.first_start = False

      session_healthy = bool(
        guard_allows_control and
        not CS.out.steerFaultTemporary and
        not CS.out.steerFaultPermanent and
        not CS.out.standstill
      )

      # WB_LKAS_SPEED_GATE: 只在车速足够高时才发起 EPS 横向请求。
      # 2026-11-29 实测（两次整车下电清故障后各试一趟）：
      #   起步 ACC 跟车 vEgo=3.5 / 4.2 m/s 发请求 -> EPS 0x02 -> 0x13 永久锁存
      #   延迟 2s / 8s 到点放行同样立刻被拒 -> 时间不是条件，车速才是
      #   vEgo >= 7.8 m/s 发请求全部正常
      _v = float(CS.out.vEgo)
      if _v >= QIN_LKAS_MIN_SPEED:
        self.qin_lkas_speed_ok = True
      elif _v < QIN_LKAS_KEEP_SPEED:
        self.qin_lkas_speed_ok = False
      if not getattr(self, "qin_lkas_speed_ok", False):
        session_healthy = False
      # WB_EPS_AWAKE_GATE: 首次建立会话前，要求 EPS 已醒(0x02)并稳定 N 秒。
      # 0xEA byte0: 0x01=空闲/休眠、0x02=行车态(已醒)、0x13=TORQUE_FAILED 锁存。
      # CS.lkas_active 为真即 byte0==0x02（实测：只有此状态才允许力矩下发）。
      # 高速(≥ 回退阈值)走旧路径，保持已验证行为。
      if self.qin_eps_active_frames == 0:
        if bool(getattr(CS, "lkas_active", False)):
          if getattr(self, "qin_awake_since_nanos", 0) == 0:
            self.qin_awake_since_nanos = now_nanos
        else:
          self.qin_awake_since_nanos = 0
        _awake_ok = (
          getattr(self, "qin_awake_since_nanos", 0) != 0 and
          (now_nanos - self.qin_awake_since_nanos) / 1e9 >= QIN_EPS_AWAKE_HOLD_S
        )
        if not _awake_ok and _v < QIN_LKAS_FALLBACK_SPEED:
          session_healthy = False
      # 可选附加延迟（默认 0，可用环境变量 BYD_QIN_LKAS_RESUME_DELAY_S 打开）
      if CS.out.standstill:
        self.qin_moving_since_nanos = 0
      elif getattr(self, "qin_moving_since_nanos", 0) == 0:
        self.qin_moving_since_nanos = now_nanos
      if QIN_LKAS_RESUME_DELAY_S > 0.0 and \
          (getattr(self, "qin_moving_since_nanos", 0) == 0 or
           (now_nanos - self.qin_moving_since_nanos) / 1e9 < QIN_LKAS_RESUME_DELAY_S):
        session_healthy = False
      control_requested = bool(
        # In SunnyPilot MADS/AOL, lateral control can remain active while the
        # longitudinal stack is not enabled. latActive is the lateral authority.
        CC.latActive and
        session_healthy
      )

      # C2 road logs show that a real lateral pause releases Qin's EPS with the
      # 0xEB prepare/inactive state (0x90), rather than holding Active+0 torque.
      # Keeping Active+0 throughout a manual turn made 0xEA assert both its
      # active and not-active bits, which correctly surfaced as a temporary
      # steering fault and prevented lateral control from resuming.  When
      # CC.latActive returns, the normal zero-torque EPS handshake below
      # re-establishes the session before any torque is applied.
      session_requested = control_requested

      # Qin's EPS needs a confirmed zero-torque handshake before first use.
      # Once confirmed, a physical brake press may make 0xEA report inactive
      # even though MADS lateral remains requested. Preserve that established
      # lateral session only for the duration of braking; all other EPS drops
      # remove torque immediately and require a fresh handshake.
      eps_session_ready = self._qin_eps_torque_allowed(
        session_requested,
        bool(getattr(CS, "lkas_active", False)),
        bool(CS.out.brakePressed),
        bool(CS.out.gasPressed),
      )
      torque_allowed = bool(eps_session_ready and control_requested)


      if torque_allowed:
        # Both openpilot torque and Qin 0xEB raw counts are left-positive.
        steer_target = float(CC.actuators.torque)
        if QinControllerParams.USE_STEERING_SPEED_LIMITER:
          rate_limit = np.interp(CS.out.vEgo, [8.3, 27.8], [132.0, 64.0])
          delta_rate = CS.steeringRateDegAbs - rate_limit
          if delta_rate < 0:
            self.steerRateLim -= 0.005 * delta_rate
            if delta_rate < -0.05:
              self.steerRateLimActive = False
            self.steerRateLim = min(self.steerRateLim, 1.0)
          else:
            if self.steerRateLimActive:
              self.steerRateLim -= 0.005 * delta_rate
            else:
              self.steerRateLim = abs(steer_target)
              self.steerRateLimActive = True
            self.steerRateLim = max(self.steerRateLim, 0.0)
          steer_target = np.clip(steer_target, -self.steerRateLim, self.steerRateLim)

        self.steer_softstart_limit = min(
          self.steer_softstart_limit + QinControllerParams.STEER_SOFTSTART_STEP,
          QinControllerParams.STEER_APPLICATION_MAX,
        )
        new_steer = int(round(steer_target * QinControllerParams.STEER_MAX))
        new_steer = int(np.clip(
          new_steer,
          -min(self.steer_softstart_limit, QinControllerParams.STEER_APPLICATION_MAX),
          min(self.steer_softstart_limit, QinControllerParams.STEER_APPLICATION_MAX),
        ))

        if QinControllerParams.USE_CHASSIS_IMU_DAMPING and CS.out.vEgo > 8.0:
          yaw_abs = abs(getattr(CS, "yaw_rate", 0.0))
          yaw_limit = np.interp(CS.out.vEgo, [8.3, 27.8], [0.44, 0.17])
          if yaw_abs > yaw_limit:
            damping = max(0.65, 1.0 - 0.5 * (yaw_abs - yaw_limit) / (yaw_limit + 1e-3))
            new_steer = int(round(new_steer * damping))

        apply_steer = apply_driver_steer_torque_limits(
          new_steer, self.apply_torque_last, CS.out.steeringTorque, QinControllerParams)
        apply_steer = int(np.clip(
          apply_steer,
          -QinControllerParams.STEER_APPLICATION_MAX,
          QinControllerParams.STEER_APPLICATION_MAX,
        ))
      else:
        self.steer_softstart_limit = 0
        self.steerRateLimActive = False
        self.steerRateLim = 1.0
        apply_steer = 0

      _keep_awake = False
      if EPS_KEEP_AWAKE:
        try:
          _mads_on = bool(CC_SP.mads.enabled)
        except (AttributeError, TypeError):
          _mads_on = False
        # 停车踩刹车会让 ACC 退出、latActive 也因停车为 false，所以不能要求它们为真。
        # 只要用户开着横向(不再在 P 挡)且无故障，就持续发 active+0 让 EPS 别睡回去。
        _parked_p = (CS.out.gearShifter == structs.CarState.GearShifter.park)
        _keep_awake = bool(
          _mads_on and
          not _parked_p and
          not torque_allowed and
          not (CS.out.steerFaultTemporary or CS.out.steerFaultPermanent)
        )
      self.apply_torque_last = apply_steer
      self.qin_lkas_counter = (self.qin_lkas_counter + 1) & 0xF
      self.qin_hud_counter = (self.qin_hud_counter + 1) & 0xF
      can_sends.append(bydcan.create_qin_steering_control(
        self.packer, apply_steer, bool(session_requested or _keep_awake), self.qin_lkas_counter,
        is_standstill=bool(CS.out.standstill and not _keep_awake),
        is_eps_active=not (CS.out.steerFaultTemporary or CS.out.steerFaultPermanent),
        cam_msg=cam_lkas,
      ))
      # WB_HUD_EFFECTIVE: 仪表 LKA 图标只在横向真正生效时显示
      # （torque_allowed = EPS 握手完成且允许发力矩），仅请求时不点亮。
      can_sends.append(bydcan.create_qin_hud_control(
        self.packer, torque_allowed, CS.lka_on, self.qin_hud_counter,
        hud_control=CC.hudControl, cam_msg=cam_hud,
      ))

    # The OP UI is the sole longitudinal gate. With it off, no host 0x32E is sent.
    if self.CP.openpilotLongitudinalControl and CC.longActive and (self.frame + 1) % QinControllerParams.ACC_STEP == 0:
      self.qin_acc_counter = (self.qin_acc_counter + 1) & 0xF
      mpc_accel = float(CC.actuators.accel)
      smoothed = self._smooth_qin_accel(mpc_accel)
      final_accel = float(np.clip(smoothed, QinControllerParams.ACCEL_OUTPUT_MIN, QinControllerParams.ACCEL_OUTPUT_MAX))

      cam_acc = getattr(CS, "cam_acc_msg", None) or {}
      # FIX(20261125): 原车 ACC 的 ACCEL_CMD 不再覆盖 OP 纵向指令。
      # 原车模块在接管期间仍在发 0x32E（被 fwd_hook 挡住不进 ESP），
      # 其轻微制动值会把 OP 的加速改成制动，造成加速-减速振荡（用户反馈"一顿一顿"）。
      # 原车 AEB 走独立 0x32F ACC_AEB，安全兜底不受影响。

      stopping = CC.actuators.longControlState == LongCtrlState.stopping
      # WB_QIN_SNG: 本版 longcontrol 已无 starting 状态（只有 off/stopping/pid），
      # 原来的 starting 分支永远不会命中 -> standstill_resume 恒 0 -> ESP 驻车不放，
      # 车停住后就再也起不来。改用「非 stopping 且要求加速且仍在静止」判定起步。
      resuming = (not stopping) and final_accel > 0.1 and CS.out.vEgo < 0.5 and bool(CS.out.standstill)
      if stopping and final_accel < -0.1:
        self.qin_standstill_state = bool(CS.out.standstill)
        standstill_resume = False
      elif resuming:
        self.qin_standstill_state = False
        standstill_resume = True
      else:
        if not CS.out.standstill:
          self.qin_standstill_state = False
        standstill_resume = False

      if not self.qin_braking_comfort_mode and final_accel < -0.08:
        self.qin_braking_comfort_mode = True
      elif self.qin_braking_comfort_mode and final_accel > 0.02:
        self.qin_braking_comfort_mode = False

      self.qin_last_final_accel = final_accel
      self.apply_accel_last = final_accel
      can_sends.append(bydcan.create_qin_acc_command(
        self.packer, final_accel, self.qin_standstill_state, standstill_resume,
        self.qin_acc_counter, cam_acc_msg=cam_acc,
        braking_comfort_mode=self.qin_braking_comfort_mode,
      ))
    elif not CC.longActive:
      # FIX(20261125): 退出纵向时补发一条 0 加速度收尾报文。
      # 直接停发 0x32E 会让 ESP 保持最后一个加速指令，
      # 表现为「ACC 已关但车还往前冲一段」。
      if self.apply_accel_last != 0.0:
        self.qin_acc_counter = (self.qin_acc_counter + 1) & 0xF
        cam_acc = getattr(CS, "cam_acc_msg", None) or {}
        can_sends.append(bydcan.create_qin_acc_command(
          self.packer, 0.0, False, False, self.qin_acc_counter,
          cam_acc_msg=cam_acc, braking_comfort_mode=False,
        ))
      self.apply_accel_last = 0.0
      self.qin_standstill_state = False
      self.qin_braking_comfort_mode = False
      self.qin_last_mpc_accel = 0.0
      self.qin_last_final_accel = 0.0

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / float(QinControllerParams.STEER_MAX)
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.accel = float(self.apply_accel_last)
    new_actuators.steeringAngleDeg = float(CS.out.steeringAngleDeg)
    self.frame += 1
    return new_actuators, can_sends
