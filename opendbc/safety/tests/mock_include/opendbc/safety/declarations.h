#ifndef MOCK_OPENDBC_SAFETY_DECLARATIONS_H
#define MOCK_OPENDBC_SAFETY_DECLARATIONS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UNUSED(x) ((void)(x))
#define GET_FLAG(value, mask) (((__typeof__(mask))(value) & (mask)) == (mask))
#define ARRAYSIZE(x) (sizeof(x) / sizeof((x)[0]))

typedef struct {
  uint8_t bus;
  uint32_t addr;
  uint8_t len;
  uint8_t data[64];
} CANPacket_t;

static inline uint8_t GET_BYTE(const CANPacket_t *msg, int i) {
  return msg->data[i];
}

static inline uint8_t GET_BIT(const CANPacket_t *msg, unsigned int bit) {
  return (msg->data[bit / 8U] >> (bit % 8U)) & 1U;
}

static inline int to_signed(int d, int bits) {
  int d_signed = d;
  if (d >= (1 << (bits - 1))) {
    d_signed -= (1 << bits);
  }
  return d_signed;
}

typedef struct {
  int values[6];
  int min;
  int max;
} sample_t;

typedef enum {
  MADS_BUTTON_NOT_PRESSED = 0,
  MADS_BUTTON_PRESSED = 1,
} MadsButtonState;

typedef struct {
  bool gas_pressed;
  bool brake_pressed;
  bool vehicle_moving;
  bool controls_allowed;
  sample_t torque_driver;
  sample_t torque_meas;
  sample_t angle_meas;
  sample_t vehicle_speed;
  MadsButtonState mads_button_press;
} SafetyState;

extern SafetyState safety;
extern bool safety_tx_suppressed;
extern uint32_t mock_microsecond_timer;

static inline uint32_t microsecond_timer_get(void) {
  return mock_microsecond_timer;
}

static inline uint32_t safety_get_ts_elapsed(uint32_t ts, uint32_t ts_last) {
  return ts - ts_last;
}

static inline void update_sample(sample_t *sample, int sample_new) {
  sample->values[0] = sample_new;
  sample->min = sample_new;
  sample->max = sample_new;
}

#define UPDATE_VEHICLE_SPEED(val) update_sample(&safety.vehicle_speed, (int)((val) * 1000.0f))

static inline void pcm_cruise_check(bool cruise_engaged) {
  safety.controls_allowed = cruise_engaged;
}

typedef enum {
  TorqueMotorLimited,
  TorqueDriverLimited,
} SteeringLimitType;

typedef struct {
  const int max_torque;
  const int max_rate_up;
  const int max_rate_down;
  const int max_rt_delta;
  const int max_torque_error;
  const SteeringLimitType type;
  const int driver_torque_allowance;
  const int driver_torque_multiplier;
} TorqueSteeringLimits;

typedef struct {
  float x[3];
  float y[3];
} AngleLookup;

typedef struct {
  const int max_angle;
  const float angle_deg_to_can;
  const AngleLookup angle_rate_up_lookup;
  const AngleLookup angle_rate_down_lookup;
} AngleSteeringLimits;

static inline bool steer_torque_cmd_checks(int desired_torque, bool steer_req, const TorqueSteeringLimits limits) {
  bool violation = false;
  if (!safety.controls_allowed && (steer_req || (desired_torque != 0))) {
    violation = true;
  }
  if ((desired_torque > limits.max_torque) || (desired_torque < -limits.max_torque)) {
    violation = true;
  }
  return violation;
}

static inline bool steer_angle_cmd_checks(int desired_angle, bool steer_req, const AngleSteeringLimits limits) {
  bool violation = false;
  if (!safety.controls_allowed && steer_req) {
    violation = true;
  }
  // Upstream opendbc/safety/lateral.h compares desired_angle directly against limits.max_angle (CAN units).
  if ((desired_angle > limits.max_angle) || (desired_angle < -limits.max_angle)) {
    violation = true;
  }
  return violation;
}

typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint8_t len;
  bool ignore_checksum;
  bool ignore_counter;
  bool ignore_quality_flag;
  uint32_t frequency;
} RxMsg;

typedef struct {
  RxMsg msg[3];
} RxCheck;

typedef struct {
  uint32_t addr;
  uint8_t bus;
  uint8_t len;
  bool check_relay;
} CanMsg;

typedef struct {
  RxCheck *rx_checks;
  size_t rx_checks_len;
  const CanMsg *tx_msgs;
  size_t tx_msgs_len;
} safety_config;

#define BUILD_SAFETY_CFG(rx, tx) \
  ((safety_config){ .rx_checks = (rx), .rx_checks_len = ARRAYSIZE(rx), .tx_msgs = (tx), .tx_msgs_len = ARRAYSIZE(tx) })

typedef struct {
  safety_config (*init)(uint16_t param);
  void (*rx)(const CANPacket_t *to_push);
  bool (*tx)(const CANPacket_t *to_send);
  bool (*fwd)(int bus, int addr);
  void (*fwd_transform)(int bus, int bus_fwd, CANPacket_t *to_fwd);
} safety_hooks;

#endif  // MOCK_OPENDBC_SAFETY_DECLARATIONS_H
