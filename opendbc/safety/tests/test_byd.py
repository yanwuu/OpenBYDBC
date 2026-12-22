#!/usr/bin/env python3
"""Static & invariant safety gate checks for opendbc/safety/modes/byd.h and values.py.

Stdlib-only so it runs cleanly in any local/CI environment without Panda build deps.
"""
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
BYD_H = os.path.join(ROOT, "opendbc/safety/modes/byd.h")
VALUES_PY = os.path.join(ROOT, "opendbc/car/byd/values.py")


def check_safety_flags():
  errors = []
  with open(VALUES_PY, "r", encoding="utf-8", errors="ignore") as f:
    vtxt = f.read()

  m = re.search(r"class\s+BydSafetyFlags\b.*?(?=\nclass\s|\Z)", vtxt, re.S)
  if not m:
    return ["BydSafetyFlags class not found in values.py"]

  block = m.group(0)
  seen = {}
  for name, val_str in re.findall(r"^\s+([A-Z0-9_]+)\s*=\s*(0x[0-9a-fA-F]+|\d+)", block, re.M):
    val = int(val_str, 0)
    if val in seen:
      errors.append(f"BydSafetyFlags bit collision: {name} == {seen[val]} == {hex(val)}")
    else:
      seen[val] = name
  return errors


def check_rx_hook_feedback_mapping():
  errors = []
  with open(BYD_H, "r", encoding="utf-8", errors="ignore") as f:
    htxt = f.read()

  # Extract 0x318 (ACC_EPS_STATE) handler
  m318 = re.search(
    r"addr\s*==\s*BYD_CANADDR_ACC_EPS_STATE\s*\)(.*?)(?=else\s+if|\n\s*\}\s*else)",
    htxt,
    re.S,
  )
  if not m318:
    errors.append("Missing BYD_CANADDR_ACC_EPS_STATE (0x318) handler in byd_rx_hook")
  else:
    body = m318.group(1)
    if "torque_meas" not in body or "angle_meas" in body:
      errors.append(
        "BUG in byd_rx_hook: 0x318 (BYD_CANADDR_ACC_EPS_STATE, torque platform) "
        "must update safety.torque_meas, NOT safety.angle_meas"
      )

  # Extract 0x1FC (ACC_EPS_STATE_SEAL) handler
  m1fc = re.search(
    r"addr\s*==\s*BYD_CANADDR_ACC_EPS_STATE_SEAL\s*\)(.*?)(?=else\s+if|\n\s*\}\s*else)",
    htxt,
    re.S,
  )
  if not m1fc:
    errors.append("Missing BYD_CANADDR_ACC_EPS_STATE_SEAL (0x1FC) handler in byd_rx_hook")
  else:
    body = m1fc.group(1)
    if "angle_meas" not in body or "torque_meas" in body:
      errors.append(
        "BUG in byd_rx_hook: 0x1FC (BYD_CANADDR_ACC_EPS_STATE_SEAL, angle platform) "
        "must update safety.angle_meas, NOT safety.torque_meas"
      )

  # Verify Qin 0xEA handler remains intact
  mea = re.search(
    r"addr\s*==\s*BYD_CANADDR_STEERING_TORQUE_ALT\s*\)(.*?)(?=else\s+if|\n\s*\}\s*else)",
    htxt,
    re.S,
  )
  if not mea or "torque_driver" not in mea.group(1):
    errors.append("Missing or broken 0xEA (BYD_CANADDR_STEERING_TORQUE_ALT) handler in byd_rx_hook")

  # Verify minimal TX whitelist: 0x3B0 PCM buttons must NOT be in TX structs
  tx_blocks = re.findall(r"static const CanMsg\s+\w+\[\]\s*=\s*\{(.*?)\};", htxt, re.S)
  for blk in tx_blocks:
    if "BYD_CANADDR_PCM_BUTTONS" in blk or "0x3B0" in blk.upper():
      errors.append("Unexpected 0x3B0 PCM_BUTTONS found in TX whitelist (violates minimal TX policy)")

  return errors


def main():
  errs = check_safety_flags() + check_rx_hook_feedback_mapping()
  print(f"[test_byd.py] Checked {os.path.relpath(BYD_H, ROOT)} & {os.path.relpath(VALUES_PY, ROOT)}")
  if errs:
    print(f"FAIL ({len(errs)} issues found):")
    for e in errs:
      print(f"  - {e}")
    return 1
  print("PASS: All safety flag and rx_hook feedback invariants verified.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
