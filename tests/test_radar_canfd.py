#!/usr/bin/env python3
"""Unit tests for opt-in CAN-FD radar filter heuristics (Seal 6 / newer BYD platforms)."""
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if ROOT not in sys.path:
  sys.path.insert(0, ROOT)

from opendbc.car.byd.radar_canfd import (
  SEAL6_DREL_VISION_BIAS_M,
  SEAL6_FAR_VALID_CNT_ON,
  Seal6CanFdRadarFilter,
)


def main():
  rf = Seal6CanFdRadarFilter()

  # 1. Empty-slot sentinels (>= 175 m) and ghost band (138..153 m) must be rejected
  assert rf.update_track(1, 175.0, 0.0, 0.05) is None
  assert rf.update_track(1, 220.0, 0.0, 0.10) is None
  assert rf.update_track(2, 144.0, 0.0, 0.05) is None
  assert rf.update_track(2, 138.0, 0.0, 0.10) is None
  assert rf.update_track(2, 153.0, 0.0, 0.15) is None
  assert rf.update_track(3, 0.4, 0.0, 0.05) is None

  # 2. Vision bias compensation (0.375 m) and distance-rate vRel ignoring VLEAD_KPH sentinel
  t1 = rf.update_track(10, 30.375, 0.2, 1.00, vlead_kph_ignored=117.8)
  assert t1 is not None and abs(t1.d_rel - 30.0) < 1e-6 and t1.measured is False
  t2 = rf.update_track(10, 29.875, 0.2, 1.10, vlead_kph_ignored=117.8)
  assert t2 is not None and abs(t2.d_rel - 29.5) < 1e-6
  assert t2.measured is True and abs(t2.v_rel - (-5.0)) < 1e-6, f"Expected vRel=-5.0, got {t2.v_rel}"

  # 3. Far-range (>100 m) requires stricter lateral gate (0.85 m) and 8-frame persistence
  assert rf.update_track(20, 120.0, 1.0, 0.05) is None  # |yRel|=1.0 > 0.85 rejected
  accepted = None
  for i in range(SEAL6_FAR_VALID_CNT_ON):
    accepted = rf.update_track(21, 120.0, 0.5, i * 0.05)
    if i < SEAL6_FAR_VALID_CNT_ON - 1:
      assert accepted is None, f"Far track accepted prematurely on frame {i + 1}"
  assert accepted is not None and abs(accepted.d_rel - (120.0 - SEAL6_DREL_VISION_BIAS_M)) < 1e-6

  # 4. Near-range (<=100 m) allows 1.2 m lateral corridor, rejects >1.2 m
  assert rf.update_track(30, 50.0, 1.1, 0.05) is not None
  assert rf.update_track(31, 50.0, 1.25, 0.05) is None

  # 5. Unphysical vRel jump (>16 m/s) is not marked measured
  rf.update_track(40, 40.0, 0.0, 2.00)
  t_jump = rf.update_track(40, 30.0, 0.0, 2.05)  # -200 m/s
  assert t_jump is not None and t_jump.measured is False and t_jump.v_rel == 0.0

  print("PASS: All Seal 6 CAN-FD radar filter gates and vRel derivation tests passed.")
  return 0


if __name__ == "__main__":
  sys.exit(main())
