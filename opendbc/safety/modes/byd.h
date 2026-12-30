#ifndef SAFETY_MODES_BYD_H
#define SAFETY_MODES_BYD_H

#include "opendbc/safety/declarations.h"

static void stock_ecu_check(bool stock_ecu_detected);

#define BYD_GET_BYTE(msg, i) ((msg)->data[(i)])
#define BYD_GET_BUS(msg) ((msg)->bus)
#define BYD_GET_ADDR(msg) ((msg)->addr)

// CAN Message IDs
#define BYD_CANADDR_IPB                   0x1F0
#define BYD_CANADDR_STEERING_TORQUE_ALT   0xEA    // 234: Qin PLUS EPS state and torque feedback
#define BYD_CANADDR_MPC_LKAS_CMD_ALT      0xEB    // 235: Qin PLUS LKAS steering torque command
#define BYD_CANADDR_ACC_MPC_STATE         0x316   // 790: LKAS passthrough and HUD state
#define BYD_CANADDR_ACC_MPC_STATE_SEAL    0x1E2
#define BYD_CANADDR_ACC_EPS_STATE         0x318   // Han/Tang/Song EPS state
#define BYD_CANADDR_ACC_EPS_STATE_SEAL    0x1FC
#define BYD_CANADDR_ACC_HUD_ADAS          0x32D   // 813: HUD and cruise state
#define BYD_CANADDR_ACC_CMD               0x32E   // 814: longitudinal accel/decel command
#define BYD_CANADDR_ACC_AEB               0x32F   // 815: AEB
#define BYD_CANADDR_PCM_BUTTONS           0x3B0
#define BYD_CANADDR_DRIVE_STATE           0x242
#define BYD_CANADDR_PEDAL                 0x342
#define BYD_CANADDR_EPS                   0x11F
#define BYD_CANADDR_CARSPEED              0x121

// CAN Bus Numbers
#define BYD_CANBUS_ESC  0
#define BYD_CANBUS_MRR  1
#define BYD_CANBUS_MPC  2

static bool byd_eps_cruiseactivated = false;
static bool byd_longitudinal_control = false;
static bool byd_qin_alt = false;

static bool byd_qin_eb_valid = false;
static bool byd_qin_316_valid = false;
static bool byd_qin_32e_valid = false;
static uint8_t byd_qin_eb_data[8];
static uint8_t byd_qin_316_data[8];
static uint32_t byd_qin_eb_ts = 0U;
static uint32_t byd_qin_316_ts = 0U;
static uint32_t byd_qin_32e_ts = 0U;

static void byd_qin_cache(const CANPacket_t *to_send, bool is_eb) {
  uint8_t *dst = is_eb ? byd_qin_eb_data : byd_qin_316_data;
  for (uint8_t i = 0U; i < 8U; i++) {
    dst[i] = BYD_GET_BYTE(to_send, i);
  }
  if (is_eb) {
    byd_qin_eb_valid = true;
    byd_qin_eb_ts = microsecond_timer_get();
  } else {
    byd_qin_316_valid = true;
    byd_qin_316_ts = microsecond_timer_get();
  }
}

static uint8_t byd_qin_checksum(const uint8_t *dat) {
  uint32_t first_bytes_sum = 0U;
  uint32_t second_bytes_sum = 0U;
  for (uint8_t i = 0U; i < 7U; i++) {
    first_bytes_sum += dat[i] >> 4U;
    second_bytes_sum += dat[i] & 0xFU;
  }
  uint32_t remainder = second_bytes_sum >> 4U;
  second_bytes_sum += 0xAU;
  first_bytes_sum += 0xFU;
  uint32_t first_part = (0x9U - first_bytes_sum) & 0xFU;
  uint32_t second_part = (0x9U - second_bytes_sum) & 0xFU;
  uint32_t high_part = (first_part + 5U + 16U - (remainder & 0xFU)) & 0xFU;
  return (uint8_t)((high_part << 4U) | second_part);
}

typedef enum {
  HAN_TANG_DMEV,
  TANG_DMI,
  SONG_PLUS_DMI,
  QIN_PLUS_DMI,
  YUAN_PLUS_DMI_ATTO3,
  SEAL
} BydPlatform;
static BydPlatform byd_platform;

static void byd_rx_hook(const CANPacket_t *to_push) {
  int bus = BYD_GET_BUS(to_push);
  int addr = BYD_GET_ADDR(to_push);

  if (bus == BYD_CANBUS_ESC) {
    if (addr == BYD_CANADDR_PEDAL) {
      safety.gas_pressed = (BYD_GET_BYTE(to_push, 0) != 0U);
      safety.brake_pressed = (BYD_GET_BYTE(to_push, 1) != 0U);
    } else if (addr == BYD_CANADDR_CARSPEED) {
      int speed_raw = ((BYD_GET_BYTE(to_push, 1) & 0x0FU) << 8) | BYD_GET_BYTE(to_push, 0);
      safety.vehicle_moving = (speed_raw != 0);
      UPDATE_VEHICLE_SPEED((float)speed_raw * 0.0719088f / 3.6f);
    } else if (addr == BYD_CANADDR_STEERING_TORQUE_ALT) {
      byd_eps_cruiseactivated = GET_BIT(to_push, 1U);
      int torque_driver_meas = ((BYD_GET_BYTE(to_push, 2) & 0x0FU) << 8) | BYD_GET_BYTE(to_push, 1);
      torque_driver_meas = to_signed(torque_driver_meas, 12);
      update_sample(&safety.torque_driver, torque_driver_meas);
    } else if (addr == BYD_CANADDR_ACC_EPS_STATE) {
      // 0x318 (B-platform torque: Han/Tang/Song/Yuan): MainTorque is 12-bit signed at byte1..byte2[3:0]
      byd_eps_cruiseactivated = GET_BIT(to_push, 1U);
      int torque_motor = ((BYD_GET_BYTE(to_push, 2) & 0x0FU) << 8) | BYD_GET_BYTE(to_push, 1);
      torque_motor = to_signed(torque_motor, 12);
      update_sample(&safety.torque_meas, torque_motor);
    } else if (addr == BYD_CANADDR_ACC_EPS_STATE_SEAL) {
      // 0x1FC (C-platform angle: Seal/QinL/Tengshi): SteerAngle is 16-bit signed (0.1 deg/LSB) at byte2..3
      byd_eps_cruiseactivated = (BYD_GET_BYTE(to_push, 0) & 0x3U) == 2U;
      int angle_meas_new = (BYD_GET_BYTE(to_push, 3) << 8) | BYD_GET_BYTE(to_push, 2);
      angle_meas_new = to_signed(angle_meas_new, 16);
      update_sample(&safety.angle_meas, angle_meas_new);
    } else if (addr == BYD_CANADDR_PCM_BUTTONS) {
      safety.mads_button_press = GET_BIT(to_push, 6U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
  } else if (bus == BYD_CANBUS_MPC) {
    if (addr == BYD_CANADDR_ACC_HUD_ADAS) {
      if (byd_platform == QIN_PLUS_DMI || byd_platform == SEAL) {
        bool cruise_engaged = GET_BIT(to_push, 20U);
        if (byd_platform == QIN_PLUS_DMI) {
          cruise_engaged = cruise_engaged && !safety.brake_pressed;
        }
        pcm_cruise_check(cruise_engaged);
      } else {
        unsigned int accstate = ((BYD_GET_BYTE(to_push, 2) >> 3) & 0x07U);
        bool cruise_engaged = (accstate == 0x3U) || (accstate == 0x5U);
        pcm_cruise_check(cruise_engaged);
      }
    }
  }

  stock_ecu_check(false);
}

static bool byd_tx_hook(const CANPacket_t *to_send) {
  const TorqueSteeringLimits BYD_QIN_STEERING_LIMITS = {
    .max_torque = 1000,
    .max_rate_up = 47,
    .max_rate_down = 67,
    .max_rt_delta = 810,
    .max_torque_error = 0,
    .type = TorqueDriverLimited,
    .driver_torque_allowance = 68,
    .driver_torque_multiplier = 3,
  };

  const TorqueSteeringLimits BYD_HANDM_STEERING_LIMITS = {
    .max_torque = 300,
    .max_rate_up = 18,
    .max_rate_down = 18,
    .max_rt_delta = 243,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };

  const AngleSteeringLimits BYD_SEAL_STEERING_LIMITS = {
    .max_angle = 3900,
    .angle_deg_to_can = 10.0f,
    .angle_rate_up_lookup = {
      {0., 5., 15.},
      {5., .8, .15}
    },
    .angle_rate_down_lookup = {
      {0., 5., 15.},
      {5., 3.5, .4}
    },
  };

  bool tx = true;

  if (BYD_GET_BUS(to_send) == BYD_CANBUS_ESC) {
    int addr = BYD_GET_ADDR(to_send);

    if (byd_platform == SEAL) {
      if (addr == BYD_CANADDR_ACC_MPC_STATE_SEAL) {
        // 0x1E2: SteerAngleCmd is 16-bit signed (0.1 deg/LSB) at byte3..4; LKAS_Active is bit 21
        int desired_angle = (BYD_GET_BYTE(to_send, 4) << 8U) | BYD_GET_BYTE(to_send, 3);
        desired_angle = to_signed(desired_angle, 16);
        bool steer_req = GET_BIT(to_send, 21U) || byd_eps_cruiseactivated;

        if (steer_angle_cmd_checks(desired_angle, steer_req, BYD_SEAL_STEERING_LIMITS)) {
          tx = false;
        }
      }
    } else if (byd_platform == QIN_PLUS_DMI) {
      if (addr == BYD_CANADDR_MPC_LKAS_CMD_ALT) {
        int desired_torque = ((BYD_GET_BYTE(to_send, 2) & 0x0FU) << 8U) | BYD_GET_BYTE(to_send, 1);
        desired_torque = to_signed(desired_torque, 12);
        bool steer_req = GET_BIT(to_send, 21U);
        bool prepare = GET_BIT(to_send, 20U);

        bool malformed = (BYD_GET_BYTE(to_send, 0) != 0U) || (prepare == steer_req) ||
                         (BYD_GET_BYTE(to_send, 3) != 0xFFU) ||
                         (BYD_GET_BYTE(to_send, 4) != 0xFFU) ||
                         (BYD_GET_BYTE(to_send, 5) != 0xFFU) ||
                         ((BYD_GET_BYTE(to_send, 6) & 0x0FU) != 0x0FU);

        if (steer_torque_cmd_checks(desired_torque, steer_req, BYD_QIN_STEERING_LIMITS) || malformed) {
          tx = false;
        } else {
          byd_qin_cache(to_send, true);
          safety_tx_suppressed = true;
        }
      } else if (addr == BYD_CANADDR_ACC_MPC_STATE) {
        byd_qin_cache(to_send, false);
        safety_tx_suppressed = true;
      } else if (addr == BYD_CANADDR_ACC_CMD) {
        if (!byd_longitudinal_control) {
          tx = false;
        } else {
          if (!safety.controls_allowed) {
            tx = false;
          }

          int raw_accel = BYD_GET_BYTE(to_send, 0);

          if ((raw_accel > 140) || (BYD_GET_BYTE(to_send, 7) != byd_qin_checksum(to_send->data))) {
            tx = false;
          }

          if (tx) {
            byd_qin_32e_valid = true;
            byd_qin_32e_ts = microsecond_timer_get();
          }
        }
      }
    } else {
      if (addr == BYD_CANADDR_ACC_MPC_STATE) {
        int desired_torque = ((BYD_GET_BYTE(to_send, 3) & 0x07U) << 8U) | BYD_GET_BYTE(to_send, 2);
        desired_torque = to_signed(desired_torque, 11);
        bool steer_req = GET_BIT(to_send, 28U) || byd_eps_cruiseactivated;

        const TorqueSteeringLimits limits = BYD_HANDM_STEERING_LIMITS;
        if (steer_torque_cmd_checks(desired_torque, steer_req, limits)) {
          tx = false;
        }
      }
    }
  }

  return tx;
}

static void byd_fwd_transform_hook(int bus, int bus_fwd, CANPacket_t *to_fwd) {
  if (!byd_qin_alt || (bus != BYD_CANBUS_MPC) || (bus_fwd != BYD_CANBUS_ESC)) {
    return;
  }
  bool is_eb = (BYD_GET_ADDR(to_fwd) == BYD_CANADDR_MPC_LKAS_CMD_ALT);
  bool is_316 = (BYD_GET_ADDR(to_fwd) == BYD_CANADDR_ACC_MPC_STATE);
  if (!is_eb && !is_316) {
    return;
  }

  bool valid = is_eb ? byd_qin_eb_valid : byd_qin_316_valid;
  uint32_t last_ts = is_eb ? byd_qin_eb_ts : byd_qin_316_ts;
  if (!valid || (safety_get_ts_elapsed(microsecond_timer_get(), last_ts) >= 250000U)) {
    return;
  }

  const uint8_t *src = is_eb ? byd_qin_eb_data : byd_qin_316_data;
  uint8_t counter = BYD_GET_BYTE(to_fwd, 6) & 0xF0U;
  for (uint8_t i = 0U; i < 8U; i++) {
    to_fwd->data[i] = src[i];
  }
  to_fwd->data[6] = (to_fwd->data[6] & 0x0FU) | counter;
  to_fwd->data[7] = 0U;
  to_fwd->data[7] = byd_qin_checksum(to_fwd->data);
}

static bool byd_fwd_hook(int bus, int addr) {
  bool block_msg = false;

  if (byd_qin_alt) {
    if ((bus == BYD_CANBUS_MPC) && byd_longitudinal_control &&
        (addr == BYD_CANADDR_ACC_CMD) && safety.controls_allowed && byd_qin_32e_valid &&
        (safety_get_ts_elapsed(microsecond_timer_get(), byd_qin_32e_ts) < 250000U)) {
      block_msg = true;
    }
  } else if (bus == BYD_CANBUS_ESC) {
    block_msg = (addr == BYD_CANADDR_ACC_EPS_STATE) ||
                (addr == BYD_CANADDR_ACC_EPS_STATE_SEAL);
  } else if (bus == BYD_CANBUS_MPC) {
    block_msg = (addr == BYD_CANADDR_ACC_MPC_STATE) ||
                (addr == BYD_CANADDR_ACC_MPC_STATE_SEAL) ||
                (addr == BYD_CANADDR_MPC_LKAS_CMD_ALT);
    if (byd_longitudinal_control && (addr == BYD_CANADDR_ACC_CMD)) {
      block_msg = true;
    }
  }

  return block_msg;
}

static safety_config byd_init(uint16_t param) {
  const uint32_t FLAG_HAN_TANG_DMEV = 0x1U;
  const uint32_t FLAG_TANG_DMI = 0x2U;
  const uint32_t FLAG_SONG_PLUS_DMI = 0x4U;
  const uint32_t FLAG_QIN_PLUS_DMI_LEGACY = 0x8U;
  const uint32_t FLAG_QIN_PLUS_DMI = 0x10U;
  const uint32_t FLAG_SEAL = 0x20U;
  const uint32_t FLAG_YUAN_PLUS_DMI_ATTO3 = 0x40U;
  const uint32_t FLAG_LONG_CONTROL = 0x80U;
  const uint32_t FLAG_QIN_REVERSED_ACC_CAN = 0x100U;
  UNUSED(FLAG_HAN_TANG_DMEV);
  UNUSED(FLAG_TANG_DMI);
  UNUSED(FLAG_SONG_PLUS_DMI);
  UNUSED(FLAG_YUAN_PLUS_DMI_ATTO3);

  safety_config ret;

  byd_longitudinal_control = GET_FLAG(param, FLAG_LONG_CONTROL);

  static RxCheck byd_handm_rx_checks[] = {
    {.msg = {{BYD_CANADDR_PEDAL,          BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_CARSPEED,       BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_EPS_STATE,  BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_HUD_ADAS,   BYD_CANBUS_MPC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_MPC_STATE,  BYD_CANBUS_MPC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
  };

  static RxCheck byd_seal_rx_checks[] = {
    {.msg = {{BYD_CANADDR_PEDAL,              BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_CARSPEED,           BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_EPS_STATE_SEAL, BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_HUD_ADAS,       BYD_CANBUS_MPC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_MPC_STATE,      BYD_CANBUS_MPC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_MPC_STATE_SEAL, BYD_CANBUS_MPC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
  };

  static RxCheck byd_qin_rx_checks[] = {
    {.msg = {{BYD_CANADDR_PEDAL,                  BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_CARSPEED,               BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_STEERING_TORQUE_ALT,    BYD_CANBUS_ESC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_HUD_ADAS,           BYD_CANBUS_MPC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_MPC_STATE,          BYD_CANBUS_MPC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_MPC_LKAS_CMD_ALT,       BYD_CANBUS_MPC, 8, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .frequency = 50U}, { 0 }, { 0 }}},
  };

  static const CanMsg BYD_HANDM_TX_MSGS[] = {
    {BYD_CANADDR_ACC_CMD,         BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_MPC_STATE,   BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_EPS_STATE,   BYD_CANBUS_MPC, 8, .check_relay = false},
  };

  static const CanMsg BYD_SEAL_TX_MSGS[] = {
    {BYD_CANADDR_ACC_CMD,            BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_MPC_STATE,      BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_MPC_STATE_SEAL, BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_EPS_STATE_SEAL, BYD_CANBUS_MPC, 8, .check_relay = false},
  };

  static const CanMsg BYD_QIN_STOCK_TX_MSGS[] = {
    {BYD_CANADDR_MPC_LKAS_CMD_ALT,  BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_MPC_STATE,     BYD_CANBUS_ESC, 8, .check_relay = false},
  };

  static const CanMsg BYD_QIN_LONG_TX_MSGS[] = {
    {BYD_CANADDR_MPC_LKAS_CMD_ALT,  BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_MPC_STATE,     BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_CMD,           BYD_CANBUS_ESC, 8, .check_relay = false},
  };

  bool use_qin = GET_FLAG(param, FLAG_QIN_PLUS_DMI) ||
                 GET_FLAG(param, FLAG_QIN_PLUS_DMI_LEGACY) ||
                 (GET_FLAG(param, FLAG_QIN_REVERSED_ACC_CAN) && GET_FLAG(param, FLAG_QIN_PLUS_DMI));
  bool use_seal = GET_FLAG(param, FLAG_SEAL);

  byd_qin_alt = use_qin;
  byd_qin_eb_valid = false;
  byd_qin_316_valid = false;
  byd_qin_32e_valid = false;

  if (use_qin) {
    byd_platform = QIN_PLUS_DMI;
    ret = byd_longitudinal_control ? BUILD_SAFETY_CFG(byd_qin_rx_checks, BYD_QIN_LONG_TX_MSGS) :
                                     BUILD_SAFETY_CFG(byd_qin_rx_checks, BYD_QIN_STOCK_TX_MSGS);
  } else if (use_seal) {
    byd_platform = SEAL;
    ret = BUILD_SAFETY_CFG(byd_seal_rx_checks, BYD_SEAL_TX_MSGS);
  } else {
    byd_platform = HAN_TANG_DMEV;
    ret = BUILD_SAFETY_CFG(byd_handm_rx_checks, BYD_HANDM_TX_MSGS);
  }

  return ret;
}

const safety_hooks byd_hooks = {
  .init = byd_init,
  .rx = byd_rx_hook,
  .tx = byd_tx_hook,
  .fwd = byd_fwd_hook,
  .fwd_transform = byd_fwd_transform_hook,
};

#endif  // SAFETY_MODES_BYD_H
