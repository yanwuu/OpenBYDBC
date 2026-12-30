#!/usr/bin/env python3
"""3-layer open-source cross-verification suite for bydcon:
  Layer 1: DBC <-> safety/modes/byd.h bit-level alignment (0xEA, 0xEB, 0x316, 0x318, 0x1E2, 0x1FC, 0x32E)
  Layer 2: Pack -> Checksum/Safety -> Unpack round-trip simulation across A/B/C platforms
  Layer 3: Comma.ai opendbc purity checks (zero /data/ hooks, zero obfuscation, C-platform RX wired)
"""
import glob
import os
import random
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DBC_DIR = os.path.join(ROOT, "opendbc/dbc")
BYD_DIR = os.path.join(ROOT, "opendbc/car/byd")
BYD_H = os.path.join(ROOT, "opendbc/safety/modes/byd.h")


def parse_dbc(path):
  msgs = {}
  cur = None
  with open(path, encoding="utf-8", errors="ignore") as f:
    for line in f:
      m = re.match(r"^\s*BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)", line)
      if m:
        cur = int(m.group(1))
        msgs[cur] = {"name": m.group(2), "dlc": int(m.group(3)), "sigs": {}}
        continue
      s = re.match(
        r"^\s+SG_\s+(\w+)\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*\(([^,]+),([^)]+)\)",
        line,
      )
      if s and cur is not None:
        msgs[cur]["sigs"][s.group(1)] = {
          "start": int(s.group(2)),
          "len": int(s.group(3)),
          "endian": int(s.group(4)),  # 1=Intel(LE), 0=Motorola(BE)
          "signed": s.group(5) == "-",
          "scale": float(s.group(6)),
          "offset": float(s.group(7)),
        }
  return msgs


def to_signed(val, bits):
  if val >= (1 << (bits - 1)):
    val -= (1 << bits)
  return val


def pack_intel(data: bytearray, start: int, length: int, raw: int):
  mask = (1 << length) - 1
  raw &= mask
  for i in range(length):
    bit_pos = start + i
    byte_idx = bit_pos // 8
    bit_idx = bit_pos % 8
    if (raw >> i) & 1:
      data[byte_idx] |= (1 << bit_idx)
    else:
      data[byte_idx] &= ~(1 << bit_idx)


def unpack_intel(data: bytes, start: int, length: int, signed: bool) -> int:
  val = 0
  for i in range(length):
    bit_pos = start + i
    if (data[bit_pos // 8] >> (bit_pos % 8)) & 1:
      val |= (1 << i)
  return to_signed(val, length) if signed else val


def py_byd_checksum(byte_key: int, dat: bytes) -> int:
  first_bytes_sum = sum(b >> 4 for b in dat[:7])
  second_bytes_sum = sum(b & 0xF for b in dat[:7])
  remainder = second_bytes_sum >> 4
  second_bytes_sum += byte_key >> 4
  first_bytes_sum += byte_key & 0xF
  first_part = ((-first_bytes_sum + 0x9) & 0xF)
  second_part = ((-second_bytes_sum + 0x9) & 0xF)
  return (((first_part + (-remainder + 5)) << 4) + second_part) & 0xFF


def c_byd_qin_checksum(dat: bytes) -> int:
  """Exact bit-for-bit Python replica of byd_qin_checksum() in opendbc/safety/modes/byd.h."""
  first_bytes_sum = 0
  second_bytes_sum = 0
  for i in range(7):
    first_bytes_sum += dat[i] >> 4
    second_bytes_sum += dat[i] & 0xF
  remainder = second_bytes_sum >> 4
  second_bytes_sum += 0xA
  first_bytes_sum += 0xF
  first_part = (0x9 - first_bytes_sum) & 0xF
  second_part = (0x9 - second_bytes_sum) & 0xF
  high_part = (first_part + 5 + 16 - (remainder & 0xF)) & 0xF
  return ((high_part << 4) | second_part) & 0xFF


def layer1_dbc_vs_safety():
  errors = []
  qzj = parse_dbc(os.path.join(DBC_DIR, "byd_qzj05.dbc"))
  gen = parse_dbc(os.path.join(DBC_DIR, "byd_generic_pt.dbc"))
  atto = parse_dbc(os.path.join(DBC_DIR, "byd_atto3.dbc"))

  # 1. Verify 0x32E (814) ACC_CMD is bit-identical across A (qzj) and B/C (generic_pt)
  a_32e = {(v["start"], v["len"], v["endian"], v["signed"]) for v in qzj[0x32E]["sigs"].values()}
  bc_32e = {(v["start"], v["len"], v["endian"], v["signed"]) for v in gen[0x32E]["sigs"].values()}
  if a_32e != bc_32e:
    errors.append("0x32E ACC_CMD bit layout diverged across byd_qzj05 and byd_generic_pt!")

  # 2. Verify B-platform 0x318 MainTorque matches byd.h (start=8, len=12, Intel signed)
  sig_318 = gen[0x318]["sigs"]["MainTorque"]
  if (sig_318["start"], sig_318["len"], sig_318["endian"], sig_318["signed"]) != (8, 12, 1, True):
    errors.append(f"0x318 MainTorque mismatch vs byd.h: {sig_318}")

  # 3. Verify C-platform 0x1FC SteerAngle matches byd.h and official byd_atto3.dbc
  sig_1fc = gen[0x1FC]["sigs"]["SteerAngle"]
  atto_1fc = atto[0x1FC]["sigs"]["TARGET_ANGLE"]
  for label, s in (("generic_pt", sig_1fc), ("atto3", atto_1fc)):
    if (s["start"], s["len"], s["endian"], s["signed"], s["scale"]) != (16, 16, 1, True, 0.1):
      errors.append(f"{label} 0x1FC angle mismatch vs byd.h: {s}")

  # 4. Verify C-platform 0x1E2 SteerAngleCmd matches byd.h and official byd_atto3.dbc
  sig_1e2 = gen[0x1E2]["sigs"]["SteerAngleCmd"]
  atto_1e2 = atto[0x1E2]["sigs"]["STEER_ANGLE"]
  for label, s in (("generic_pt", sig_1e2), ("atto3", atto_1e2)):
    if (s["start"], s["len"], s["endian"], s["signed"], s["scale"]) != (24, 16, 1, True, 0.1):
      errors.append(f"{label} 0x1E2 angle mismatch vs byd.h: {s}")
  if gen[0x1E2]["sigs"]["LKAS_Active"]["start"] != 21 or atto[0x1E2]["sigs"]["STEER_REQ"]["start"] != 21:
    errors.append("0x1E2 active bit must be at bit 21 to match byd.h GET_BIT(to_send, 21U)")

  # 5. Verify B-platform 0x316 LKAS_Output matches byd.h (start=16, len=11, Intel signed)
  sig_316 = gen[0x316]["sigs"]["LKAS_Output"]
  if (sig_316["start"], sig_316["len"], sig_316["endian"], sig_316["signed"]) != (16, 11, 1, True):
    errors.append(f"0x316 LKAS_Output mismatch vs byd.h: {sig_316}")

  # 6. Verify C-platform BYD_SEAL_STEERING_LIMITS uses native 0.1 deg/LSB (max_angle=3900, angle_deg_to_can=10.0f)
  with open(BYD_H, encoding="utf-8", errors="ignore") as f:
    htxt = f.read()
  m_lim = re.search(r"BYD_SEAL_STEERING_LIMITS\s*=\s*\{(.*?)\};", htxt, re.S)
  if not m_lim:
    errors.append("Missing BYD_SEAL_STEERING_LIMITS in byd.h")
  else:
    blk = m_lim.group(1)
    m_max = re.search(r"\.max_angle\s*=\s*(\d+)", blk)
    m_scale = re.search(r"\.angle_deg_to_can\s*=\s*([0-9.]+)f?", blk)
    if not m_max or not m_scale or int(m_max.group(1)) != 3900 or abs(float(m_scale.group(1)) - 10.0) > 1e-6:
      errors.append(f"BYD_SEAL_STEERING_LIMITS scaling mismatch in byd.h: {blk.strip()}")
    with open(os.path.join(BYD_DIR, "values.py"), encoding="utf-8", errors="ignore") as f:
      vtxt = f.read()
    m_val = re.search(r"class\s+AngleControllerParams\b.*?STEER_ANGLE_MAX\s*=\s*([0-9.]+)", vtxt, re.S)
    if not m_val or float(m_val.group(1)) > int(m_max.group(1)) / float(m_scale.group(1)) + 1e-6:
      errors.append("AngleControllerParams.STEER_ANGLE_MAX exceeds byd.h BYD_SEAL_STEERING_LIMITS")

  return errors


def layer2_roundtrip_sim():
  errors = []
  rng = random.Random(20261222)

  # 1. Checksum equivalence: Python byd_qzj05_checksum(0xAF, dat) == C byd_qin_checksum(dat)
  for _ in range(100):
    payload = bytes(rng.getrandbits(8) for _ in range(7))
    py_c = py_byd_checksum(0xAF, payload)
    c_c = c_byd_qin_checksum(payload)
    if py_c != c_c:
      errors.append(f"Checksum mismatch on {payload.hex()}: py={py_c:#x} vs c={c_c:#x}")
      break

  # 2. Platform B 0x318 MainTorque pack -> byd.h extract equivalence
  for trq in (-300, -1, 0, 1, 299, 300):
    buf = bytearray(8)
    pack_intel(buf, 8, 12, trq)
    byd_h_val = to_signed(((buf[2] & 0x0F) << 8) | buf[1], 12)
    if byd_h_val != trq:
      errors.append(f"0x318 roundtrip mismatch: expected {trq}, byd.h got {byd_h_val}")

  # 3. Platform C 0x1E2 SteerAngleCmd & 0x1FC SteerAngle pack -> byd.h extract (native 0.1 deg/LSB)
  for deg in (-390.0, -360.5, -12.3, 0.0, 45.7, 390.0):
    raw = int(round(deg / 0.1))
    buf_1e2 = bytearray(8)
    pack_intel(buf_1e2, 24, 16, raw)
    byd_h_1e2 = to_signed((buf_1e2[4] << 8) | buf_1e2[3], 16)
    if byd_h_1e2 != raw:
      errors.append(f"0x1E2 angle roundtrip mismatch at {deg} deg: got {byd_h_1e2}")

    buf_1fc = bytearray(8)
    pack_intel(buf_1fc, 16, 16, raw)
    byd_h_1fc = to_signed((buf_1fc[3] << 8) | buf_1fc[2], 16)
    if byd_h_1fc != raw:
      errors.append(f"0x1FC angle roundtrip mismatch at {deg} deg: got {byd_h_1fc}")

  # 4. Platform A 0xEB Qin torque packet -> byd.h extract & malformed check
  for trq in (-1000, -250, 0, 250, 1000):
    buf = bytearray([0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x0F, 0x00])
    pack_intel(buf, 8, 12, trq)
    buf[2] |= (1 << 5)  # bit 21 active=1, bit 20 prepare=0
    buf[7] = c_byd_qin_checksum(bytes(buf[:7]))
    byd_h_trq = to_signed(((buf[2] & 0x0F) << 8) | buf[1], 12)
    steer_req = (buf[2] >> 5) & 1
    prepare = (buf[2] >> 4) & 1
    malformed = (buf[0] != 0) or (prepare == steer_req) or (buf[3:6] != b"\xFF\xFF\xFF") or ((buf[6] & 0x0F) != 0x0F)
    if byd_h_trq != trq or malformed:
      errors.append(f"0xEB roundtrip failed for trq={trq}: got={byd_h_trq}, malformed={malformed}")

  return errors


def layer3_comma_purity():
  errors = []
  # 1. Zero /data/ filesystem hooks in opendbc/car/byd/*.py
  for p in sorted(glob.glob(os.path.join(BYD_DIR, "*.py"))):
    with open(p, encoding="utf-8", errors="ignore") as f:
      txt = f.read()
    if "/data/" in txt:
      errors.append(f"Non-comma /data/ filesystem path found in {os.path.relpath(p, ROOT)}")
    if re.search(r"\bCID_[A-Z]{6}\b|\bsig_[a-z]{6}\b|server_connect", txt):
      errors.append(f"Obfuscated or auth artifact found in {os.path.relpath(p, ROOT)}")

  # 2. Zero obfuscated names in opendbc/dbc/*.dbc
  for p in sorted(glob.glob(os.path.join(DBC_DIR, "*.dbc"))):
    with open(p, encoding="utf-8", errors="ignore") as f:
      txt = f.read()
    if re.search(r"\bCID_[A-Z]{6}\b|\bsig_[a-z]{6}\b", txt):
      errors.append(f"Obfuscated signal/message found in {os.path.relpath(p, ROOT)}")

  # 3. C-platform RX must be wired in carstate.py
  with open(os.path.join(BYD_DIR, "carstate.py"), encoding="utf-8", errors="ignore") as f:
    cstxt = f.read()
  for req in ("PLATFORM_SEAL_ANGLE", "ACC_EPS_STATE_SEAL", "ACC_MPC_STATE_SEAL"):
    if req not in cstxt:
      errors.append(f"C-platform RX missing '{req}' in opendbc/car/byd/carstate.py")

  return errors


def layer4_dbc_scaling_sanity():
  errors = []
  dbc = parse_dbc(os.path.join(DBC_DIR, "byd_generic_pt.dbc"))
  # 1. AXAY Ax and AxOffset must share identical Bosch ESP scale & offset
  ax = dbc[0x223]["sigs"]["Ax"]
  ax_off = dbc[0x223]["sigs"]["AxOffset"]
  if ax["scale"] != ax_off["scale"] or abs(ax["scale"] - 0.027126736) > 1e-8:
    errors.append(f"byd_generic_pt.dbc: 0x223 AXAY scale mismatch Ax={ax['scale']} AxOffset={ax_off['scale']}")
  if ax["offset"] != ax_off["offset"] or abs(ax["offset"] - (-21.592881856)) > 1e-6:
    errors.append(f"byd_generic_pt.dbc: 0x223 AXAY offset mismatch Ax={ax['offset']} AxOffset={ax_off['offset']}")

  # 2. YAW_RATE exact Bosch ESP scale
  yr = dbc[0x222]["sigs"]["YawRate"]
  yr_off = dbc[0x222]["sigs"]["YawRateOffset"]
  if yr["scale"] != yr_off["scale"] or abs(yr["scale"] - 0.002132603) > 1e-8:
    errors.append(f"byd_generic_pt.dbc: 0x222 YAW_RATE scale mismatch YawRate={yr['scale']} Offset={yr_off['scale']}")

  # 3. PEDAL must use 0..100% scale (not 0.01 deadzone)
  for sig in ("AcceleratorPedal", "BrakePedal"):
    sc = dbc[0x342]["sigs"][sig]["scale"]
    if abs(sc - 0.3921568) > 1e-6:
      errors.append(f"byd_generic_pt.dbc: 0x342 PEDAL.{sig} scale={sc}, expected 0.3921568 (0..100%)")

  # 4. carstate.py must not truncate PEDAL values with int()
  with open(os.path.join(BYD_DIR, "carstate.py"), encoding="utf-8", errors="ignore") as f:
    cstxt = f.read()
  if re.search(r'int\(\s*cp\.vl\["PEDAL"\]', cstxt):
    errors.append("carstate.py must not cast cp.vl['PEDAL'] with int() (causes pedal deadzone)")

  # 5. byd_tangdm_radar.dbc sanity: all 4 tracks have positive LatDist_tang scale and valid RelSpeed_tang name
  radar = parse_dbc(os.path.join(DBC_DIR, "byd_tangdm_radar.dbc"))
  for cid in (849, 850, 851, 852):
    if "RelSpeed_tang" not in radar[cid]["sigs"]:
      errors.append(f"byd_tangdm_radar.dbc: BO_ {cid} missing clean 'RelSpeed_tang' signal")
    lat = radar[cid]["sigs"]["LatDist_tang"]
    if lat["scale"] <= 0:
      errors.append(f"byd_tangdm_radar.dbc: BO_ {cid} LatDist_tang has non-positive scale {lat['scale']}")

  return errors


def layer5_dbc_structural_integrity():
  errors = []
  # Ensure duplicate byd_han_dmev_2020.dbc stays removed
  if os.path.exists(os.path.join(DBC_DIR, "byd_han_dmev_2020.dbc")):
    errors.append("Duplicate byd_han_dmev_2020.dbc must not coexist with byd_generic_pt.dbc")

  strict_dbcs = ("byd_generic_pt.dbc", "byd_atto3.dbc", "byd_tangdm_radar.dbc")
  for name in strict_dbcs:
    path = os.path.join(DBC_DIR, name)
    msgs = {}
    vals = []
    cur = None
    with open(path, encoding="utf-8", errors="ignore") as f:
      for line in f:
        m = re.match(r"^\s*BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)", line)
        if m:
          cur = int(m.group(1))
          if cur in msgs:
            errors.append(f"{name}: duplicate BO_ {cur}")
          msgs[cur] = {"name": m.group(2), "dlc": int(m.group(3)), "sigs": {}}
          continue
        s = re.match(r'^\s+SG_\s+(\S+)\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*\(([^,]+),([^)]+)\)\s*\[([^|]+)\|([^\]]+)\]', line)
        if s and cur is not None:
          msgs[cur]["sigs"][s.group(1)] = (
            int(s.group(2)), int(s.group(3)), int(s.group(4)), s.group(5),
            float(s.group(6)), float(s.group(7)), float(s.group(8)), float(s.group(9))
          )
          continue
        v = re.match(r'^\s*VAL_\s+(\d+)\s+(\S+)\s+(.*);', line)
        if v:
          vals.append((int(v.group(1)), v.group(2), [int(x) for x in re.findall(r'(\d+)\s+"[^"]*"', v.group(3))]))

    for cid, m in msgs.items():
      dlc_bits = m["dlc"] * 8
      owner = {}
      for sname, (start, length, endian, sign, scale, offset, dmin, dmax) in m["sigs"].items():
        bits = []
        if endian == 1:
          bits = [start + i for i in range(length)]
        else:
          b = start
          for _ in range(length):
            bits.append(b)
            b = b + 15 if b % 8 == 0 else b - 1
        for b in bits:
          if b < 0 or b >= dlc_bits:
            errors.append(f"{name}: 0x{cid:03X} {m['name']}.{sname} bit {b} out of DLC={dlc_bits}")
            break
          if b in owner:
            if not (name == "byd_atto3.dbc" and cid == 0x32D and {sname, owner[b]} == {"ACC_ON2", "ACC_STATE"}):
              errors.append(f"{name}: 0x{cid:03X} {m['name']}.{sname} overlaps {owner[b]} at bit {b}")
            break
          owner[b] = sname
        rmin, rmax = (-(1 << (length - 1)), (1 << (length - 1)) - 1) if sign == "-" else (0, (1 << length) - 1)
        pmin, pmax = min(rmin * scale + offset, rmax * scale + offset), max(rmin * scale + offset, rmax * scale + offset)
        if dmax < dmin or dmax > pmax + 1e-3 or dmin < pmin - 1e-3:
          errors.append(f"{name}: 0x{cid:03X} {m['name']}.{sname} range [{dmin:g}|{dmax:g}] outside physical [{pmin:g}|{pmax:g}]")
    for cid, sname, nums in vals:
      if cid not in msgs or sname not in msgs[cid]["sigs"]:
        errors.append(f"{name}: VAL_ {cid} {sname} references missing signal")
      else:
        max_raw = (1 << msgs[cid]["sigs"][sname][1]) - 1
        bad = [n for n in nums if n > max_raw]
        if bad:
          errors.append(f"{name}: VAL_ 0x{cid:03X} {sname} overflows {msgs[cid]['sigs'][sname][1]}b: {bad}")

  return errors


def main():
  e1 = layer1_dbc_vs_safety()
  e2 = layer2_roundtrip_sim()
  e3 = layer3_comma_purity()
  e4 = layer4_dbc_scaling_sanity()
  e5 = layer5_dbc_structural_integrity()
  all_errs = e1 + e2 + e3 + e4 + e5
  print("[test_cross_verify.py] Layer 1 (DBC <-> byd.h bit-level):", "PASS" if not e1 else f"FAIL ({len(e1)})")
  print("[test_cross_verify.py] Layer 2 (Pack/Checksum/Unpack sim):", "PASS" if not e2 else f"FAIL ({len(e2)})")
  print("[test_cross_verify.py] Layer 3 (Comma purity & C-RX wired):", "PASS" if not e3 else f"FAIL ({len(e3)})")
  print("[test_cross_verify.py] Layer 4 (DBC scaling & pedal sanity):", "PASS" if not e4 else f"FAIL ({len(e4)})")
  print("[test_cross_verify.py] Layer 5 (DBC structural integrity):", "PASS" if not e5 else f"FAIL ({len(e5)})")
  if all_errs:
    for e in all_errs:
      print(f"  - {e}")
    return 1
  print("PASS: All 5 cross-verification layers passed.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
