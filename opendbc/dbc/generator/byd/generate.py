#!/usr/bin/env python3
"""Modular DBC generator for OpenBYDBC (comma.ai opendbc/dbc/generator style).

Assembles opendbc/dbc/byd_generic_pt.dbc from modular fragments:
  - byd_chassis_common.dbc (shared chassis, longitudinal 0x32E, pedal, IMU, radar, BSD)
  - byd_lat_b_eps.dbc      (Platform B torque steering: 0x316, 0x318)
  - byd_lat_c_angle.dbc    (Platform C angle steering: 0x1E2, 0x1FC)

Usage:
  python3 opendbc/dbc/generator/byd/generate.py          # regenerate byd_generic_pt.dbc
  python3 opendbc/dbc/generator/byd/generate.py --check  # verify byte-for-byte match (CI)
"""
import os
import re
import sys

GEN_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DBC = os.path.abspath(os.path.join(GEN_DIR, "../../byd_generic_pt.dbc"))
FRAGMENTS = (
  "byd_chassis_common.dbc",
  "byd_lat_b_eps.dbc",
  "byd_lat_c_angle.dbc",
)


def build_dbc() -> str:
  header = ""
  bo_blocks = {}
  val_lines = {}
  for idx, fname in enumerate(FRAGMENTS):
    with open(os.path.join(GEN_DIR, fname), "r", encoding="utf-8") as f:
      txt = f.read()
    if idx == 0:
      hm = re.match(r"^(.*?)(?=^BO_\s+\d+)", txt, re.S | re.M)
      assert hm, f"Missing DBC header in {fname}"
      header = hm.group(1).rstrip()
    for m in re.finditer(r"(^BO_\s+(\d+)\s+.*?)(?=^BO_\s+\d+|^VAL_\s+\d+|\Z)", txt, re.S | re.M):
      cid = int(m.group(2))
      assert cid not in bo_blocks, f"Duplicate BO_ {cid} across generator fragments"
      bo_blocks[cid] = m.group(1).strip()
    for m in re.finditer(r"^VAL_\s+(\d+)\s+.*$", txt, re.M):
      cid = int(m.group(1))
      val_lines.setdefault(cid, []).append(m.group(0).strip())

  parts = [header]
  for cid in sorted(bo_blocks):
    parts.append(bo_blocks[cid])
  all_vals = []
  for cid in sorted(val_lines):
    all_vals.extend(val_lines[cid])
  if all_vals:
    parts.append("\n".join(all_vals))
  return "\n\n".join(parts) + "\n"


def main() -> int:
  rendered = build_dbc()
  if "--check" in sys.argv:
    with open(OUT_DBC, "r", encoding="utf-8") as f:
      current = f.read()
    if current != rendered:
      print("FAIL: opendbc/dbc/byd_generic_pt.dbc is out of sync with opendbc/dbc/generator/byd/.")
      print("Run: python3 opendbc/dbc/generator/byd/generate.py")
      return 1
    print("PASS: opendbc/dbc/byd_generic_pt.dbc matches modular generator sources byte-for-byte.")
    return 0

  with open(OUT_DBC, "w", encoding="utf-8") as f:
    f.write(rendered)
  print(f"Generated {OUT_DBC} from {len(FRAGMENTS)} modular fragments.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
