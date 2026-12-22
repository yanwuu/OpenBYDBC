#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "opendbc/safety/declarations.h"

SafetyState safety;
bool safety_tx_suppressed = false;
uint32_t mock_microsecond_timer = 1000000U;

static void stock_ecu_check(bool stock_ecu_detected) {
  UNUSED(stock_ecu_detected);
}

#include "opendbc/safety/modes/byd.h"

void sim_init(uint16_t param) {
  memset(&safety, 0, sizeof(safety));
  safety_tx_suppressed = false;
  mock_microsecond_timer = 1000000U;
  byd_eps_cruiseactivated = false;
  (void)byd_hooks.init(param);
}

void sim_advance_us(uint32_t delta_us) {
  mock_microsecond_timer += delta_us;
}

void sim_rx(uint8_t bus, uint32_t addr, const uint8_t *data, uint8_t len) {
  CANPacket_t p;
  memset(&p, 0, sizeof(p));
  p.bus = bus;
  p.addr = addr;
  p.len = len;
  memcpy(p.data, data, len > 8 ? 8 : len);
  byd_hooks.rx(&p);
}

bool sim_tx(uint8_t bus, uint32_t addr, const uint8_t *data, uint8_t len) {
  CANPacket_t p;
  memset(&p, 0, sizeof(p));
  p.bus = bus;
  p.addr = addr;
  p.len = len;
  memcpy(p.data, data, len > 8 ? 8 : len);
  safety_tx_suppressed = false;
  return byd_hooks.tx(&p);
}

bool sim_fwd(int bus, int addr) {
  return byd_hooks.fwd(bus, addr);
}

void sim_fwd_transform(int bus, int bus_fwd, uint32_t addr, uint8_t *data, uint8_t len) {
  CANPacket_t p;
  memset(&p, 0, sizeof(p));
  p.bus = (uint8_t)bus;
  p.addr = addr;
  p.len = len;
  memcpy(p.data, data, len > 8 ? 8 : len);
  byd_hooks.fwd_transform(bus, bus_fwd, &p);
  memcpy(data, p.data, len > 8 ? 8 : len);
}

int sim_get_controls_allowed(void) { return safety.controls_allowed ? 1 : 0; }
int sim_get_gas_pressed(void) { return safety.gas_pressed ? 1 : 0; }
int sim_get_brake_pressed(void) { return safety.brake_pressed ? 1 : 0; }
int sim_get_torque_meas(void) { return safety.torque_meas.values[0]; }
int sim_get_torque_driver(void) { return safety.torque_driver.values[0]; }
int sim_get_angle_meas(void) { return safety.angle_meas.values[0]; }
int sim_get_tx_suppressed(void) { return safety_tx_suppressed ? 1 : 0; }
