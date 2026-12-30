# Kommu (`kommuai/opendbc`) Cross-Reference Backlog

Reference baseline: `https://github.com/kommuai/opendbc` (MIT License), branch `bumpbump @ 0e1787f7` (2026-12-29), cross-checked against `origin/master @ f912b4b5`, `origin/pick_sng @ 2d2a4a3a`, `origin/ultra @ 33fa06e6`, and `origin/codex/byd-sealion8-dmi @ 7786b1d9`.

## Adopted Cleanly (Zero Impact on Platform A)

- **Platform C safety scaling fix**: `opendbc/safety/modes/byd.h` now uses native `0.1 deg/LSB` (`max_angle = 3900`, `angle_deg_to_can = 10.0f`), updates `safety.vehicle_speed` from `0x121`, and matches upstream `opendbc/safety/lateral.h` in mock tests.
- **Platform C angle controller hardening**: `AngleControllerParams.STEER_ANGLE_MAX = 390.0`, 2 Hz 1st-order low-pass filter, `±10°` measured-angle window, rising-edge snap to live `steeringAngleDeg`, and opt-in `BydFlags.ANGLE_DRIVER_OVERRIDE_RELEASE` (100 Hz zero-request TX during override).
- **Standalone CAN-FD radar assets**: `opendbc/dbc/generator/byd/byd_radar_fd.py` (generates `byd_radar_fd.dbc` and `byd_radar_seal6_fd.dbc`) and opt-in `opendbc/car/byd/radar_canfd.py` (ignores `VLEAD_KPH` sentinels, applies `0.375 m` vision bias, filters `>= 175 m` empty slots and `138..153 m` ghost band).

## Deferred — Requires Real-Car CAN Logs Before Merging

Do not overwrite existing OpenBYDBC definitions until verified against real domestic vehicle CAN logs:

- **`0x418` (`BSD_RADAR` / `BSM`) bit layout**: Kommu commit `0e1787f7` (2026-12-29) changed `LEFT_APPROACH` / `RIGHT_APPROACH` to `5|1@0+` and `6|1@0+`; OpenBYDBC currently uses `9|2@0+` and `11|2@0+`. Verify per model/year with turn-signal/blindspot logs.
- **`0x294` (`BELT` / `METER_CLUSTER`)**: Verify four-door (`1, 3, 5, 7`) and driver seatbelt (`17`) bits across domestic Han/Tang/Song/Yuan models.
- **`0x1E2` / `0x1FC` front-24-bit fields**: Kommu defines `SET_ME_X01`, `SET_ME_XE` (`0xE` standstill / `0xB` moving), `UNKNOWN=2773` on `0x1E2`, and `0.1 Nm/LSB` `MAIN_TORQUE` on `0x1FC`. Verify against real Platform C captures before changing `byd_lat_c_angle.dbc` or `bydcan.py`.
- **`0x3B0` distance-button personality mapping**: Kommu maps `SET_DISTANCE` (1–4 bars) and `INC/DEC_DISTANCE_BTN` to `LongitudinalPersonality` with `distance_button_authoritative`. Verify `0x3B0` bit positions match domestic `PCM_BUTTONS` first.
- **Additional overseas / newer models**: `BYD_M6`, `BYD_ATTO3_ULTRA`, `BYD_SEALION7`, `BYD_SHARK`, `BYD_SEALION8_DMI` (note `BYD_SHARK` and `BYD_SEALION8_DMI` lack fingerprints in Kommu `bumpbump`, and `BYD_YUAN_PLUS_EV` vs `BYD_ATTO_3` differ on whether `0x1E2/0x1FC` are present).
- **`0x32E` safety lower-bound check**: Adding `min_accel` in `byd.h` requires aligning per-platform `0x32E` scaling (`0.05, -5.0` vs Kommu `1.0, -100.0`).

## Explicitly Rejected (Safety Red Lines / Bugs)

- **`create_steering_torque_spoof_camera` (`0x1FC` bus 2 random torque offset `±5–10 Nm`)**: Spoofs driver hands-on torque feedback to suppress warnings; violates OpenBYDBC safety principles.
- **`create_resume_sequence` (`0x3B0` SET+RES button injection)**: Violates OpenBYDBC's strict `0x3B0` TX prohibition (note Kommu's own `bumpbump` `byd_tx_pcm_buttons_violation` also blocks SET/RES TX).
- **`carcontroller_mpc_lka.py` line 48 (`CS.out.aEgo` speed-limiter bug)**: Must remain `CS.out.vEgo` (already correct in OpenBYDBC).
- **`byd_compute_checksum` (`0xFF - sum`)**: Domestic Qin/generic `0xEB`/`0x316`/`0x32E` checksums are verified nibble-sum with `byte_key = 0xAF`.
