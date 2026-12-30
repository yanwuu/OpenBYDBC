#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "opendbc/safety/declarations.h"

SafetyState safety;
bool safety_tx_suppressed = false;
uint32_t mock_microsecond_timer = 1000000U;

static void stock_ecu_check(bool stock_ecu_detected) {
  UNUSED(stock_ecu_detected);
}

#include "opendbc/safety/modes/byd.h"

static void reset_state(void) {
  memset(&safety, 0, sizeof(safety));
  safety_tx_suppressed = false;
  mock_microsecond_timer = 1000000U;
  byd_eps_cruiseactivated = false;
}

static CANPacket_t make_pkt(uint8_t bus, uint32_t addr, const uint8_t d[8]) {
  CANPacket_t p;
  memset(&p, 0, sizeof(p));
  p.bus = bus;
  p.addr = addr;
  p.len = 8;
  memcpy(p.data, d, 8);
  return p;
}

static bool tx_whitelisted(safety_config cfg, uint8_t bus, uint32_t addr) {
  for (size_t i = 0; i < cfg.tx_msgs_len; i++) {
    if ((cfg.tx_msgs[i].bus == bus) && (cfg.tx_msgs[i].addr == addr)) {
      return true;
    }
  }
  return false;
}

static void test_platform_a_qin(void) {
  reset_state();
  safety_config cfg_stock = byd_hooks.init(0x10U);  // QIN_PLUS_DMI without LONG
  assert(byd_platform == QIN_PLUS_DMI);
  assert(tx_whitelisted(cfg_stock, 0, 0xEB));
  assert(tx_whitelisted(cfg_stock, 0, 0x316));
  assert(!tx_whitelisted(cfg_stock, 0, 0x32E));
  assert(!tx_whitelisted(cfg_stock, 0, 0x3B0));

  safety_config cfg_long = byd_hooks.init(0x90U);   // QIN_PLUS_DMI | LONG_CONTROL
  assert(tx_whitelisted(cfg_long, 0, 0x32E));
  assert(!tx_whitelisted(cfg_long, 0, 0x3B0));

  // RX: pedal & speed & 0xEA signed driver torque
  uint8_t pedal_on[8] = {10, 0, 0, 0, 0, 0, 0, 0};
  CANPacket_t p = make_pkt(0, 0x342, pedal_on);
  byd_hooks.rx(&p);
  assert(safety.gas_pressed && !safety.brake_pressed);

  uint8_t pedal_brake[8] = {0, 5, 0, 0, 0, 0, 0, 0};
  p = make_pkt(0, 0x342, pedal_brake);
  byd_hooks.rx(&p);
  assert(!safety.gas_pressed && safety.brake_pressed);

  // 0x32D cruise bit 20 blocked when brake_pressed == true on Qin
  uint8_t hud_on[8] = {0, 0, (1U << 4), 0, 0, 0, 0, 0};  // bit 20
  p = make_pkt(2, 0x32D, hud_on);
  byd_hooks.rx(&p);
  assert(!safety.controls_allowed);

  // Release brake -> cruise engages
  uint8_t pedal_off[8] = {0};
  p = make_pkt(0, 0x342, pedal_off);
  byd_hooks.rx(&p);
  p = make_pkt(2, 0x32D, hud_on);
  byd_hooks.rx(&p);
  assert(safety.controls_allowed);

  // 0xEA negative 12-bit signed driver torque (-250 = 0xF06)
  uint8_t ea_neg[8] = {0x02, 0x06, 0x0F, 0, 0, 0, 0, 0};
  p = make_pkt(0, 0xEA, ea_neg);
  byd_hooks.rx(&p);
  assert(byd_eps_cruiseactivated);
  assert(safety.torque_driver.values[0] == -250);

  // TX 0xEB valid torque (-500 = 0xE0C), bit21=1, bit20=0, bytes3..5=0xFF, byte6[3:0]=0xF
  uint8_t eb_ok[8] = {0x00, 0x0C, 0x2E, 0xFF, 0xFF, 0xFF, 0x0F, 0x00};
  eb_ok[7] = byd_qin_checksum(eb_ok);
  p = make_pkt(0, 0xEB, eb_ok);
  safety_tx_suppressed = false;
  assert(byd_hooks.tx(&p) == true);
  assert(safety_tx_suppressed == true);

  // TX 0xEB malformed (prepare == steer_req) must be rejected
  uint8_t eb_bad[8] = {0x00, 0x0C, 0x3E, 0xFF, 0xFF, 0xFF, 0x0F, 0x00};
  p = make_pkt(0, 0xEB, eb_bad);
  assert(byd_hooks.tx(&p) == false);

  // TX 0xEB exceeding max_torque (1050 > 1000) must be rejected
  uint8_t eb_over[8] = {0x00, (uint8_t)(1050 & 0xFF), (uint8_t)(0x20 | ((1050 >> 8) & 0x0F)), 0xFF, 0xFF, 0xFF, 0x0F, 0x00};
  p = make_pkt(0, 0xEB, eb_over);
  assert(byd_hooks.tx(&p) == false);

  // fwd_transform rewrites 0xEB preserving counter nibble and updating checksum
  uint8_t mpc_eb[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0xA0, 0x00};
  CANPacket_t fwd_p = make_pkt(2, 0xEB, mpc_eb);
  byd_hooks.fwd_transform(2, 0, &fwd_p);
  assert(fwd_p.data[1] == 0x0C);
  assert((fwd_p.data[6] & 0xF0U) == 0xA0U);
  assert(fwd_p.data[7] == byd_qin_checksum(fwd_p.data));

  // TX 0x32E longitudinal: bad checksum rejected, raw_accel > 140 rejected, valid accepted
  uint8_t acc_bad_cs[8] = {100, 0, 0, 0, 0, 0, 0, 0x00};
  acc_bad_cs[7] = (uint8_t)(byd_qin_checksum(acc_bad_cs) ^ 0xFFU);
  p = make_pkt(0, 0x32E, acc_bad_cs);
  assert(byd_hooks.tx(&p) == false);

  uint8_t acc_over[8] = {141, 0, 0, 0, 0, 0, 0, 0};
  acc_over[7] = byd_qin_checksum(acc_over);
  p = make_pkt(0, 0x32E, acc_over);
  assert(byd_hooks.tx(&p) == false);

  uint8_t acc_ok[8] = {120, 0, 0, 0, 0, 0, 0, 0};
  acc_ok[7] = byd_qin_checksum(acc_ok);
  p = make_pkt(0, 0x32E, acc_ok);
  assert(byd_hooks.tx(&p) == true);
  assert(byd_hooks.fwd(2, 0x32E) == true);  // blocked while fresh (<250ms)

  mock_microsecond_timer += 300000U;  // expire cache
  assert(byd_hooks.fwd(2, 0x32E) == false);
}

static void test_platform_b_handm(void) {
  reset_state();
  safety_config cfg = byd_hooks.init(0x01U);  // HAN_TANG_DMEV
  assert(byd_platform == HAN_TANG_DMEV);
  assert(tx_whitelisted(cfg, 0, 0x316));
  assert(tx_whitelisted(cfg, 2, 0x318));
  assert(!tx_whitelisted(cfg, 0, 0x3B0));

  // RX 0x318 signed 12-bit MainTorque (-200 = 0xF38)
  uint8_t eps_318[8] = {0x02, 0x38, 0x0F, 0, 0, 0, 0, 0};
  CANPacket_t p = make_pkt(0, 0x318, eps_318);
  byd_hooks.rx(&p);
  assert(byd_eps_cruiseactivated);
  assert(safety.torque_meas.values[0] == -200);

  // TX 0x316 rejected when controls_allowed == false
  uint8_t lkas_ok[8] = {0, 0, 150, 0x10, 0, 0, 0, 0};  // +150, bit28=1
  p = make_pkt(0, 0x316, lkas_ok);
  assert(byd_hooks.tx(&p) == false);

  // RX 0x32D accstate=3 -> controls_allowed=true
  uint8_t hud_b[8] = {0, 0, (3U << 3), 0, 0, 0, 0, 0};
  p = make_pkt(2, 0x32D, hud_b);
  byd_hooks.rx(&p);
  assert(safety.controls_allowed);

  // TX 0x316 +150 allowed, +301 rejected
  p = make_pkt(0, 0x316, lkas_ok);
  assert(byd_hooks.tx(&p) == true);

  uint8_t lkas_over[8] = {0, 0, (uint8_t)(301 & 0xFF), (uint8_t)(0x10 | ((301 >> 8) & 0x07)), 0, 0, 0, 0};
  p = make_pkt(0, 0x316, lkas_over);
  assert(byd_hooks.tx(&p) == false);

  // FWD blocking
  assert(byd_hooks.fwd(0, 0x318) == true);
  assert(byd_hooks.fwd(2, 0x316) == true);
  assert(byd_hooks.fwd(2, 0x32E) == false);  // LONG_CONTROL off
}

static void test_platform_c_seal(void) {
  reset_state();
  safety_config cfg = byd_hooks.init(0xA0U);  // SEAL | LONG_CONTROL
  assert(byd_platform == SEAL);
  assert(tx_whitelisted(cfg, 0, 0x1E2));
  assert(tx_whitelisted(cfg, 2, 0x1FC));
  assert(!tx_whitelisted(cfg, 0, 0x3B0));

  // RX 0x121 vehicle speed updates safety.vehicle_speed (raw=1000 -> ~19.975 m/s -> 19974 mm/s)
  uint8_t spd_121[8] = {0xE8, 0x03, 0, 0, 0, 0, 0, 0};
  CANPacket_t p_spd = make_pkt(0, 0x121, spd_121);
  byd_hooks.rx(&p_spd);
  assert(safety.vehicle_moving);
  assert(safety.vehicle_speed.values[0] > 19900 && safety.vehicle_speed.values[0] < 20100);

  // RX 0x1FC signed 16-bit SteerAngle (-12.5 deg -> raw -125 = 0xFF83, native 0.1 deg/LSB)
  uint8_t eps_1fc[8] = {0x02, 0x00, 0x83, 0xFF, 0, 0, 0, 0};
  CANPacket_t p = make_pkt(0, 0x1FC, eps_1fc);
  byd_hooks.rx(&p);
  assert(byd_eps_cruiseactivated);
  assert(safety.angle_meas.values[0] == -125);

  // TX 0x1E2 rejected when controls_allowed == false
  uint8_t ang_ok[8] = {0, 0, (1U << 5), 0xC8, 0x00, 0, 0, 0};  // +20.0 deg (raw 200), bit21=1
  p = make_pkt(0, 0x1E2, ang_ok);
  assert(byd_hooks.tx(&p) == false);

  // RX 0x32D bit 20 -> controls_allowed=true
  uint8_t hud_c[8] = {0, 0, (1U << 4), 0, 0, 0, 0, 0};
  p = make_pkt(2, 0x32D, hud_c);
  byd_hooks.rx(&p);
  assert(safety.controls_allowed);

  // TX 0x1E2 +20.0 deg and +390.0 deg (raw 3900) allowed
  p = make_pkt(0, 0x1E2, ang_ok);
  assert(byd_hooks.tx(&p) == true);

  uint8_t ang_max[8] = {0, 0, (1U << 5), (uint8_t)(3900 & 0xFF), (uint8_t)((3900 >> 8) & 0xFF), 0, 0, 0};
  p = make_pkt(0, 0x1E2, ang_max);
  assert(byd_hooks.tx(&p) == true);

  // TX 0x1E2 exceeding max_angle (390.1 deg -> raw 3901 > 3900; 400.0 deg -> raw 4000 > 3900) rejected
  uint8_t ang_over_1[8] = {0, 0, (1U << 5), (uint8_t)(3901 & 0xFF), (uint8_t)((3901 >> 8) & 0xFF), 0, 0, 0};
  p = make_pkt(0, 0x1E2, ang_over_1);
  assert(byd_hooks.tx(&p) == false);

  uint8_t ang_over[8] = {0, 0, (1U << 5), (uint8_t)(4000 & 0xFF), (uint8_t)((4000 >> 8) & 0xFF), 0, 0, 0};
  p = make_pkt(0, 0x1E2, ang_over);
  assert(byd_hooks.tx(&p) == false);

  // FWD blocking
  assert(byd_hooks.fwd(0, 0x1FC) == true);
  assert(byd_hooks.fwd(2, 0x1E2) == true);
  assert(byd_hooks.fwd(2, 0x32E) == true);  // LONG_CONTROL on
}

int main(void) {
  test_platform_a_qin();
  test_platform_b_handm();
  test_platform_c_seal();
  printf("PASS: Compiled opendbc/safety/modes/byd.h and passed all A/B/C C runtime safety tests.\n");
  return 0;
}
