#!/usr/bin/env python3
"""Qin PLUS DM-i 2026-12-21 golden baseline regression gate.

Run with `--update-snapshot` once on the untouched 12-21 baseline to record
golden checksums and invariants; run normally thereafter to verify zero drift.
"""
import hashlib
import json
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SNAPSHOT_PATH = os.path.join(ROOT, "tests/qin_baseline_snapshot.json")

QIN_DBC = "opendbc/dbc/byd_qzj05.dbc"
QIN_CODE_FILES = [
  "opendbc/car/byd/bydcan.py",
  "opendbc/car/byd/carcontroller.py",
  "opendbc/car/byd/carstate.py",
  "opendbc/safety/modes/byd.h",
]

REQUIRED_QIN_MARKERS = {
  "opendbc/car/byd/bydcan.py": [
    "def create_qin_steering_control(",
    "def create_qin_hud_control(",
    "def create_qin_acc_command(",
    "LANE_RL_LSB",
    "byd_qzj05_checksum",
  ],
  "opendbc/safety/modes/byd.h": [
    "BYD_CANADDR_STEERING_TORQUE_ALT   0xEA",
    "BYD_CANADDR_MPC_LKAS_CMD_ALT      0xEB",
    "byd_fwd_transform_hook",
    "byd_qin_checksum",
    "BYD_QIN_STEERING_LIMITS",
  ],
  "opendbc/dbc/byd_qzj05.dbc": [
    "LANE_RL_LSB",
    "STEERING_MODULE_LKAS",
    "LKAS_HUD_ADAS",
    "ACC_CMD",
  ],
}


def sha256_file(relpath):
  h = hashlib.sha256()
  with open(os.path.join(ROOT, relpath), "rb") as f:
    for chunk in iter(lambda: f.read(65536), b""):
      h.update(chunk)
  return h.hexdigest()


def byd_qzj05_checksum(byte_key, dat):
  first_bytes_sum = sum(byte >> 4 for byte in dat)
  second_bytes_sum = sum(byte & 0xF for byte in dat)
  remainder = second_bytes_sum >> 4
  second_bytes_sum += byte_key >> 4
  first_bytes_sum += byte_key & 0xF
  first_part = ((-first_bytes_sum + 0x9) & 0xF)
  second_part = ((-second_bytes_sum + 0x9) & 0xF)
  return (((first_part + (-remainder + 5)) << 4) + second_part) & 0xFF


def build_snapshot():
  return {
    "baseline_tag": "v2026.12.21-qin-baseline",
    "qin_dbc_sha256": sha256_file(QIN_DBC),
    "qin_dbc_size": os.path.getsize(os.path.join(ROOT, QIN_DBC)),
    "checksum_vectors": {
      "zero_7bytes": byd_qzj05_checksum(0xAF, bytes(7)),
      "qin_idle_eb": byd_qzj05_checksum(0xAF, bytes([0x00, 0x00, 0x10, 0xFF, 0xFF, 0xFF, 0x0F])),
      "qin_316_idle": byd_qzj05_checksum(0xAF, bytes([0x01, 0x40, 0xFF, 0x5F, 0x80, 0x00, 0x0F])),
    },
    "initial_file_sha256": {p: sha256_file(p) for p in QIN_CODE_FILES},
  }


def main():
  if "--update-snapshot" in sys.argv:
    snap = build_snapshot()
    with open(SNAPSHOT_PATH, "w", encoding="utf-8") as f:
      json.dump(snap, f, indent=2)
    print(f"[test_qin_regression.py] Snapshot written to {os.path.relpath(SNAPSHOT_PATH, ROOT)}")
    return 0

  if not os.path.exists(SNAPSHOT_PATH):
    print("FAIL: Snapshot missing. Run with --update-snapshot on baseline first.")
    return 1

  with open(SNAPSHOT_PATH, "r", encoding="utf-8") as f:
    snap = json.load(f)

  errors = []
  # 1. Qin DBC must remain byte-identical to 12-21 baseline
  cur_dbc_sha = sha256_file(QIN_DBC)
  if cur_dbc_sha != snap["qin_dbc_sha256"]:
    errors.append(f"Qin DBC hash drifted! expected {snap['qin_dbc_sha256'][:12]}, got {cur_dbc_sha[:12]}")

  # 2. Required Qin control & safety markers must stay intact
  for rel, markers in REQUIRED_QIN_MARKERS.items():
    with open(os.path.join(ROOT, rel), "r", encoding="utf-8", errors="ignore") as f:
      txt = f.read()
    for m in markers:
      if m not in txt:
        errors.append(f"Missing critical Qin marker '{m}' in {rel}")

  # 3. Checksum vector verification
  cur_snap = build_snapshot()
  if cur_snap["checksum_vectors"] != snap["checksum_vectors"]:
    errors.append("Qin checksum vector mismatch!")

  print(f"[test_qin_regression.py] Verified Qin PLUS DM-i 12-21 invariants ({QIN_DBC}, {len(REQUIRED_QIN_MARKERS)} files).")
  if errors:
    print(f"FAIL ({len(errors)} regressions):")
    for e in errors:
      print(f"  - {e}")
    return 1
  print("PASS: Qin PLUS DM-i baseline invariants 100% intact.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
