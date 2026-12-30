#!/usr/bin/env python3
"""Modular DBC generator for OpenBYDBC (comma.ai opendbc/dbc/generator style).

Assembles production DBCs from modular source fragments:
  1. opendbc/dbc/byd_generic_pt.dbc (Platforms B & C):
     - byd_chassis_common.dbc (shared chassis, longitudinal 0x32E, pedal, IMU, radar, BSD)
     - byd_lat_b_eps.dbc      (Platform B torque steering: 0x316, 0x318)
     - byd_lat_c_angle.dbc    (Platform C angle steering: 0x1E2, 0x1FC)
  2. opendbc/dbc/byd_qzj05.dbc (Platform A - Qin PLUS DM-i 12-21 baseline):
     - byd_qin_a_chassis.dbc  (Platform A chassis, wheel speed, IMU, pedal, buttons, BSM)
     - byd_qin_a_adas.dbc     (Platform A 0xEA/0xEB EPS/LKAS, 0x316 HUD, 0x32D/0x32E/0x32F ACC)

Usage:
  python3 opendbc/dbc/generator/byd/generate.py          # regenerate all managed DBCs
  python3 opendbc/dbc/generator/byd/generate.py --check  # verify byte-for-byte match (CI)
"""
import os
import re
import sys

GEN_DIR = os.path.dirname(os.path.abspath(__file__))
DBC_DIR = os.path.abspath(os.path.join(GEN_DIR, "../.."))
if GEN_DIR not in sys.path:
  sys.path.insert(0, GEN_DIR)

import byd_radar_fd

TARGETS = (
  (
    "byd_generic_pt.dbc",
    ("byd_chassis_common.dbc", "byd_lat_b_eps.dbc", "byd_lat_c_angle.dbc"),
    None,
  ),
  (
    "byd_qzj05.dbc",
    ("byd_qin_a_chassis.dbc", "byd_qin_a_adas.dbc"),
    (234, 235, 287, 834, 546, 547, 790, 814),  # exact CM_ group order of immutable 12-21 baseline
  ),
)


def build_dbc(fragments, cm_order=None) -> str:
  header = ""
  bo_blocks = {}
  cm_lines = {}
  val_lines = {}
  for idx, fname in enumerate(fragments):
    with open(os.path.join(GEN_DIR, fname), "r", encoding="utf-8") as f:
      txt = f.read()
    if idx == 0:
      hm = re.match(r"^(.*?)(?=^BO_\s+\d+)", txt, re.S | re.M)
      assert hm, f"Missing DBC header in {fname}"
      header = hm.group(1).rstrip()
    for m in re.finditer(r"(^BO_\s+(\d+)\s+.*?)(?=^BO_\s+\d+|^CM_\s+|^VAL_\s+\d+|\Z)", txt, re.S | re.M):
      cid = int(m.group(2))
      assert cid not in bo_blocks, f"Duplicate BO_ {cid} across generator fragments"
      bo_blocks[cid] = m.group(1).strip()
    for m in re.finditer(r"^CM_\s+SG_\s+(\d+)\s+.*$", txt, re.M):
      cid = int(m.group(1))
      cm_lines.setdefault(cid, []).append(m.group(0).strip())
    for m in re.finditer(r"^VAL_\s+(\d+)\s+.*$", txt, re.M):
      cid = int(m.group(1))
      val_lines.setdefault(cid, []).append(m.group(0).strip())

  parts = [header]
  for cid in sorted(bo_blocks):
    parts.append(bo_blocks[cid])

  all_cms = []
  if cm_lines:
    order = list(cm_order) if cm_order else sorted(cm_lines)
    for cid in order:
      all_cms.extend(cm_lines.get(cid, []))
    for cid in sorted(cm_lines):
      if cid not in order:
        all_cms.extend(cm_lines[cid])
  if all_cms:
    parts.append("\n".join(all_cms))

  all_vals = []
  for cid in sorted(val_lines):
    all_vals.extend(val_lines[cid])
  if all_vals:
    parts.append("\n".join(all_vals))
  return "\n\n".join(parts) + "\n"


def main() -> int:
  check_only = "--check" in sys.argv
  failed = False
  for out_name, fragments, cm_order in TARGETS:
    out_path = os.path.join(DBC_DIR, out_name)
    rendered = build_dbc(fragments, cm_order=cm_order)
    if check_only:
      with open(out_path, "r", encoding="utf-8") as f:
        current = f.read()
      if current != rendered:
        print(f"FAIL: opendbc/dbc/{out_name} is out of sync with opendbc/dbc/generator/byd/.")
        failed = True
      else:
        print(f"PASS: opendbc/dbc/{out_name} matches modular generator sources byte-for-byte.")
    else:
      with open(out_path, "w", encoding="utf-8") as f:
        f.write(rendered)
      print(f"Generated opendbc/dbc/{out_name} from {len(fragments)} modular fragments.")

  for out_name, rendered in byd_radar_fd.generate().items():
    out_path = os.path.join(DBC_DIR, out_name)
    if check_only:
      with open(out_path, "r", encoding="utf-8") as f:
        current = f.read()
      if current != rendered:
        print(f"FAIL: opendbc/dbc/{out_name} is out of sync with byd_radar_fd.py.")
        failed = True
      else:
        print(f"PASS: opendbc/dbc/{out_name} matches byd_radar_fd.py byte-for-byte.")
    else:
      with open(out_path, "w", encoding="utf-8") as f:
        f.write(rendered)
      print(f"Generated opendbc/dbc/{out_name} from byd_radar_fd.py.")

  return 1 if failed else 0


if __name__ == "__main__":
  sys.exit(main())
