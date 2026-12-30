#!/usr/bin/env python3
"""Pure-software end-to-end closed-loop simulation across BYD Platforms A, B, and C.

Wires:
  1. Real opendbc/car/byd/bydcan.py packing functions (via DBC-backed CANPacker)
  2. Real opendbc/dbc/*.dbc signal bit layouts & scaling
  3. Real compiled C opendbc/safety/modes/byd.h (loaded as shared library via ctypes)
"""
import ctypes
import importlib.util
import os
import re
import subprocess
import sys
import tempfile
import types

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DBC_DIR = os.path.join(ROOT, "opendbc/dbc")


def parse_dbc(path):
  by_id, by_name = {}, {}
  cur = None
  with open(path, encoding="utf-8", errors="ignore") as f:
    for line in f:
      m = re.match(r"^\s*BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)", line)
      if m:
        cid = int(m.group(1))
        cur = {"id": cid, "name": m.group(2), "dlc": int(m.group(3)), "sigs": {}}
        by_id[cid] = cur
        by_name[m.group(2)] = cur
        continue
      s = re.match(
        r"^\s+SG_\s+(\S+)\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*\(([^,]+),([^)]+)\)",
        line,
      )
      if s and cur is not None:
        cur["sigs"][s.group(1)] = {
          "start": int(s.group(2)),
          "len": int(s.group(3)),
          "endian": int(s.group(4)),  # 1=Intel, 0=Motorola
          "signed": s.group(5) == "-",
          "scale": float(s.group(6)),
          "offset": float(s.group(7)),
        }
  return by_id, by_name


def _bit_positions(start, length, endian):
  if endian == 1:
    return [start + i for i in range(length)]
  # Motorola MSB-first in DBC sawtooth numbering -> return LSB-first for uniform packing
  bits_msb = []
  b = start
  for _ in range(length):
    bits_msb.append(b)
    b = b + 15 if b % 8 == 0 else b - 1
  return list(reversed(bits_msb))


def pack_signal(buf: bytearray, sig: dict, phys_val: float):
  raw = int(round((float(phys_val) - sig["offset"]) / sig["scale"]))
  mask = (1 << sig["len"]) - 1
  raw &= mask
  for i, bp in enumerate(_bit_positions(sig["start"], sig["len"], sig["endian"])):
    if (raw >> i) & 1:
      buf[bp // 8] |= (1 << (bp % 8))
    else:
      buf[bp // 8] &= ~(1 << (bp % 8))


def unpack_signal(buf: bytes, sig: dict) -> float:
  val = 0
  for i, bp in enumerate(_bit_positions(sig["start"], sig["len"], sig["endian"])):
    if (buf[bp // 8] >> (bp % 8)) & 1:
      val |= (1 << i)
  if sig["signed"] and val >= (1 << (sig["len"] - 1)):
    val -= (1 << sig["len"])
  return val * sig["scale"] + sig["offset"]


class DbcCANPacker:
  def __init__(self, dbc_path):
    self.by_id, self.by_name = parse_dbc(dbc_path)

  def make_can_msg(self, name_or_id, bus, values):
    msg = self.by_id[name_or_id] if isinstance(name_or_id, int) else self.by_name[name_or_id]
    buf = bytearray(msg["dlc"])
    for k, v in values.items():
      if k in msg["sigs"]:
        pack_signal(buf, msg["sigs"][k], v)
    return (msg["id"], bytes(buf), bus)


def load_bydcan_module():
  """Load real opendbc/car/byd/bydcan.py with minimal opendbc.car stubs."""
  if "opendbc" not in sys.modules:
    pkg_opendbc = types.ModuleType("opendbc")
    pkg_car = types.ModuleType("opendbc.car")
    pkg_byd = types.ModuleType("opendbc.car.byd")
    mod_structs = types.ModuleType("opendbc.car.structs")
    mod_values = types.ModuleType("opendbc.car.byd.values")

    class CanBus:
      ESC = 0
      MRR = 1
      MPC = 2

    class CarControllerParams:
      STEER_MAX = 300
      STEER_DELTA_UP = 18
      STEER_DELTA_DOWN = 18
      K_DASHSPEED = 0.0719088

    mod_structs.CarState = types.SimpleNamespace(GearShifter=types.SimpleNamespace())
    mod_structs.CarControl = types.SimpleNamespace(
      HUDControl=types.SimpleNamespace(
        VisualAlert=types.SimpleNamespace(steerRequired=1, ldw=2, fcw=3, brakePressed=4)
      )
    )
    mod_values.CanBus = CanBus
    mod_values.CarControllerParams = CarControllerParams
    pkg_car.structs = mod_structs
    sys.modules["opendbc"] = pkg_opendbc
    sys.modules["opendbc.car"] = pkg_car
    sys.modules["opendbc.car.structs"] = mod_structs
    sys.modules["opendbc.car.byd"] = pkg_byd
    sys.modules["opendbc.car.byd.values"] = mod_values

  spec = importlib.util.spec_from_file_location(
    "opendbc.car.byd.bydcan", os.path.join(ROOT, "opendbc/car/byd/bydcan.py")
  )
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def compile_safety_lib():
  so_path = os.path.join(tempfile.gettempdir(), "libbyd_safety_sim.so")
  cmd = [
    "cc", "-shared", "-fPIC", "-Wall", "-Wextra", "-Werror",
    f"-I{ROOT}",
    f"-I{os.path.join(ROOT, 'opendbc/safety/tests/mock_include')}",
    os.path.join(ROOT, "opendbc/safety/tests/byd_c_bridge.c"),
    "-o", so_path,
  ]
  subprocess.check_call(cmd)
  lib = ctypes.CDLL(so_path)
  lib.sim_init.argtypes = [ctypes.c_uint16]
  lib.sim_advance_us.argtypes = [ctypes.c_uint32]
  lib.sim_rx.argtypes = [ctypes.c_uint8, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint8]
  lib.sim_tx.argtypes = [ctypes.c_uint8, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint8]
  lib.sim_tx.restype = ctypes.c_bool
  lib.sim_fwd.argtypes = [ctypes.c_int, ctypes.c_int]
  lib.sim_fwd.restype = ctypes.c_bool
  lib.sim_fwd_transform.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint8]
  return lib, so_path


def test_platform_a_closed_loop(bydcan, lib):
  packer = DbcCANPacker(os.path.join(DBC_DIR, "byd_qzj05.dbc"))
  lib.sim_init(0x90)  # QIN_PLUS_DMI | LONG_CONTROL

  # Engage cruise via 0x32D bit 20 with brake released
  lib.sim_rx(0, 0x342, bytes(8), 8)
  lib.sim_rx(2, 0x32D, bytes([0, 0, 1 << 4, 0, 0, 0, 0, 0]), 8)
  assert lib.sim_get_controls_allowed() == 1

  # Pack 0xEB via real bydcan.create_qin_steering_control -> C byd_tx_hook -> C fwd_transform -> unpack
  for trq in (-800, -150, 0, 250, 900):
    addr, dat, bus = bydcan.create_qin_steering_control(packer, trq, steer_req=True, raw_cnt=5)
    assert addr == 0xEB and bus == 0
    assert lib.sim_tx(bus, addr, dat, 8), f"Qin 0xEB rejected for torque={trq}"
    assert lib.sim_get_tx_suppressed() == 1

    # Simulate MPC forwarding 0xEB on bus 2 with live counter nibble 0x70
    mpc_frame = ctypes.create_string_buffer(bytes([0, 0, 0, 0, 0, 0, 0x70, 0]), 8)
    lib.sim_fwd_transform(2, 0, 0xEB, mpc_frame, 8)
    out = mpc_frame.raw
    assert (out[6] & 0xF0) == 0x70
    assert out[7] == bydcan.byd_qzj05_checksum(0xAF, out[:7] + b"\x00")
    # Verify torque bit-for-bit in transformed frame
    raw_trq = ((out[2] & 0x0F) << 8) | out[1]
    if raw_trq >= 2048:
      raw_trq -= 4096
    assert raw_trq == trq, f"Qin transformed torque mismatch: {raw_trq} != {trq}"

  # Pack 0x32E via real bydcan.create_qin_acc_command -> C byd_tx_hook
  for accel in (-2.5, -0.5, 0.0, 1.2):
    addr, dat, bus = bydcan.create_qin_acc_command(packer, accel, False, False, 3)
    assert addr == 0x32E and bus == 0
    assert lib.sim_tx(bus, addr, dat, 8), f"Qin 0x32E rejected for accel={accel}"
    decoded = unpack_signal(dat, packer.by_id[0x32E]["sigs"]["ACCEL_CMD"])
    assert abs(decoded - accel) <= 0.051


def test_platform_b_closed_loop(bydcan, lib):
  packer = DbcCANPacker(os.path.join(DBC_DIR, "byd_generic_pt.dbc"))
  lib.sim_init(0x81)  # HAN_TANG_DMEV | LONG_CONTROL

  # Verify 0x342 PEDAL light-press threshold (0.3921568 scale + float > 0.5 eliminates 39% deadzone)
  sig_brake = packer.by_id[0x342]["sigs"]["BrakePedal"]
  for raw_val, expect_pressed in ((0, False), (1, False), (2, True), (10, True), (100, True)):
    pkt = bytes([0, raw_val, 0, 0, 0, 0, 0, 0])
    pct = unpack_signal(pkt, sig_brake)
    assert (pct > 0.5) == expect_pressed, f"Pedal raw={raw_val} pct={pct} expect={expect_pressed}"
    lib.sim_rx(0, 0x342, pkt, 8)
    assert lib.sim_get_brake_pressed() == (1 if raw_val > 0 else 0)

  # Engage cruise via 0x32D accstate=3
  lib.sim_rx(0, 0x342, bytes(8), 8)
  lib.sim_rx(2, 0x32D, bytes([0, 0, 3 << 3, 0, 0, 0, 0, 0]), 8)
  assert lib.sim_get_controls_allowed() == 1

  # Pack 0x316 via real bydcan.create_steering_control -> C byd_tx_hook
  dummy_cam = {k: 0 for k in packer.by_id[0x316]["sigs"]}
  hud = types.SimpleNamespace(leftLaneVisible=True, rightLaneVisible=True, leftLaneDepart=False, rightLaneDepart=False)
  for trq in (-300, -100, 0, 120, 300):
    addr, dat, bus = bydcan.create_steering_control(packer, None, dummy_cam, trq, False, True, hud, counter=2)
    assert addr == 0x316 and bus == 0
    assert lib.sim_tx(bus, addr, dat, 8), f"Platform B 0x316 rejected for trq={trq}"
    decoded = unpack_signal(dat, packer.by_id[0x316]["sigs"]["LKAS_Output"])
    assert decoded == trq

  # Over-limit torque (301) must be rejected by compiled C byd.h
  addr, dat, bus = bydcan.create_steering_control(packer, None, dummy_cam, 301, False, True, hud, counter=3)
  assert not lib.sim_tx(bus, addr, dat, 8), "Platform B 0x316 failed to reject over-limit torque 301"


def test_platform_c_closed_loop(bydcan, lib):
  packer = DbcCANPacker(os.path.join(DBC_DIR, "byd_generic_pt.dbc"))
  lib.sim_init(0xA0)  # SEAL | LONG_CONTROL

  # Engage cruise via 0x32D bit 20
  lib.sim_rx(2, 0x32D, bytes([0, 0, 1 << 4, 0, 0, 0, 0, 0]), 8)
  assert lib.sim_get_controls_allowed() == 1

  # Feed 0x1FC feedback into C byd_rx_hook and verify native 0.1 deg/LSB angle_meas
  for deg in (-120.5, -15.0, 0.0, 33.4, 240.0, 390.0):
    _, dat_1fc, _ = packer.make_can_msg("ACC_EPS_STATE_SEAL", 0, {"EPS_State": 2, "SteerAngle": deg})
    lib.sim_rx(0, 0x1FC, dat_1fc, 8)
    assert lib.sim_get_angle_meas() == int(round(deg * 10))

    # Pack 0x1E2 via real bydcan.create_angle_control -> C byd_tx_hook -> unpack
    dummy_cam = {k: 0 for k in packer.by_id[0x1E2]["sigs"]}
    addr, dat_1e2, bus = bydcan.create_angle_control(packer, None, dummy_cam, deg, 3.0, True, False, counter=4)
    assert addr == 0x1E2 and bus == 0
    assert lib.sim_tx(bus, addr, dat_1e2, 8), f"Platform C 0x1E2 rejected for angle={deg}"
    decoded = unpack_signal(dat_1e2, packer.by_id[0x1E2]["sigs"]["SteerAngleCmd"])
    assert abs(decoded - deg) <= 0.11

  # Over-limit angle (400.0 deg > 390.0 deg safety cap) must be rejected by compiled C byd.h
  dummy_cam = {k: 0 for k in packer.by_id[0x1E2]["sigs"]}
  addr, dat_over, bus = bydcan.create_angle_control(packer, None, dummy_cam, 400.0, 3.0, True, False, counter=5)
  assert not lib.sim_tx(bus, addr, dat_over, 8), "Platform C 0x1E2 failed to reject over-limit angle 400.0 deg"


def main():
  bydcan = load_bydcan_module()
  lib, so_path = compile_safety_lib()
  try:
    test_platform_a_closed_loop(bydcan, lib)
    print("[test_e2e_closed_loop.py] Platform A (Qin 0xEB/0x32E -> C byd.h -> fwd_transform): PASS")
    test_platform_b_closed_loop(bydcan, lib)
    print("[test_e2e_closed_loop.py] Platform B (Han/Tang 0x316/0x342 -> C byd.h): PASS")
    test_platform_c_closed_loop(bydcan, lib)
    print("[test_e2e_closed_loop.py] Platform C (Seal 0x1E2/0x1FC -> C byd.h): PASS")
    print("PASS: All A/B/C end-to-end closed-loop simulations passed.")
  finally:
    if os.path.exists(so_path):
      os.remove(so_path)
  return 0


if __name__ == "__main__":
  sys.exit(main())
