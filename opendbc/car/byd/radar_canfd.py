#!/usr/bin/env python3
"""Opt-in CAN-FD front radar filtering helpers for newer BYD platforms.

Standalone and disabled by default (enable only after real-car validation with
BYD_RADAR_CANFD=1). Incorporates verified filtering heuristics documented in
MIT-licensed kommuai/opendbc (opendbc/dbc/generator/byd/byd_radar.py and
opendbc/car/byd/radar_interface.py):
  - Ignore Seal 6 VLEAD_KPH @ bit 112 (stuck at ~117.8 / ~25.6 kph sentinels
    in ~71% of valid tracks); derive vRel from LONG_DIST rate instead.
  - Subtract steady radar-to-vision bias (0.375 m).
  - Reject empty-slot sentinels (LONG_DIST >= 175.0 m).
  - Reject ghost band (138.0 <= LONG_DIST <= 153.0 m).
  - Enforce stricter lateral corridor (0.85 m) and persistence (>= 8 frames)
    above 100.0 m.
"""
from dataclasses import dataclass
from typing import Dict, Optional

SEAL6_DREL_VISION_BIAS_M = 0.375
SEAL6_INVALID_DREL_MIN_M = 0.5
SEAL6_EMPTY_SENTINEL_MIN_M = 175.0
SEAL6_GHOST_BAND_MIN_M = 138.0
SEAL6_GHOST_BAND_MAX_M = 153.0
SEAL6_FAR_DREL_M = 100.0
SEAL6_YREL_ABS_MAX_M = 1.2
SEAL6_FAR_YREL_ABS_MAX_M = 0.85
SEAL6_FAR_VALID_CNT_ON = 8
SEAL6_VREL_ABS_MAX_MPS = 16.0
SEAL6_MAX_DT_S = 0.5


@dataclass
class FilteredRadarTrack:
  track_id: int
  d_rel: float
  y_rel: float
  v_rel: float
  measured: bool


class Seal6CanFdRadarFilter:
  """Stateful per-track gate and distance-rate vRel estimator for Seal 6 CAN-FD radar."""

  def __init__(self):
    self._valid_counts: Dict[int, int] = {}
    self._last_sample: Dict[int, tuple[float, float]] = {}  # track_id -> (ts_s, d_rel)

  def reset_track(self, track_id: int) -> None:
    self._valid_counts.pop(track_id, None)
    self._last_sample.pop(track_id, None)

  @staticmethod
  def is_raw_distance_rejected(raw_long_dist_m: float) -> bool:
    if raw_long_dist_m < SEAL6_INVALID_DREL_MIN_M:
      return True
    if raw_long_dist_m >= SEAL6_EMPTY_SENTINEL_MIN_M:
      return True
    if SEAL6_GHOST_BAND_MIN_M <= raw_long_dist_m <= SEAL6_GHOST_BAND_MAX_M:
      return True
    return False

  def update_track(
    self,
    track_id: int,
    raw_long_dist_m: float,
    raw_lat_dist_m: float,
    ts_s: float,
    vlead_kph_ignored: Optional[float] = None,
  ) -> Optional[FilteredRadarTrack]:
    """Filter one Seal 6 track and return FilteredRadarTrack if accepted.

    Note: vlead_kph_ignored is intentionally unused because stock VLEAD_KPH
    emits sentinel values (~117.8 / ~25.6 kph) that cause phantom braking.
    """
    del vlead_kph_ignored

    if self.is_raw_distance_rejected(raw_long_dist_m):
      self.reset_track(track_id)
      return None

    d_rel = float(raw_long_dist_m) - SEAL6_DREL_VISION_BIAS_M
    if d_rel < SEAL6_INVALID_DREL_MIN_M:
      self.reset_track(track_id)
      return None

    y_limit = SEAL6_FAR_YREL_ABS_MAX_M if d_rel > SEAL6_FAR_DREL_M else SEAL6_YREL_ABS_MAX_M
    if abs(raw_lat_dist_m) > y_limit:
      self.reset_track(track_id)
      return None

    valid_cnt = self._valid_counts.get(track_id, 0) + 1
    self._valid_counts[track_id] = valid_cnt

    v_rel = 0.0
    measured = False
    prev = self._last_sample.get(track_id)
    if prev is not None:
      prev_ts, prev_d = prev
      dt = float(ts_s) - prev_ts
      if 0.0 < dt <= SEAL6_MAX_DT_S:
        est_v_rel = (d_rel - prev_d) / dt
        if abs(est_v_rel) <= SEAL6_VREL_ABS_MAX_MPS:
          v_rel = est_v_rel
          measured = True
    self._last_sample[track_id] = (float(ts_s), d_rel)

    if d_rel > SEAL6_FAR_DREL_M and valid_cnt < SEAL6_FAR_VALID_CNT_ON:
      return None

    return FilteredRadarTrack(
      track_id=int(track_id),
      d_rel=d_rel,
      y_rel=float(raw_lat_dist_m),
      v_rel=v_rel,
      measured=measured,
    )
