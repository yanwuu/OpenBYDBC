# OpenBYDBC

**English** | [简体中文](README.zh-CN.md)

Experimental BYD vehicle port, DBC library, Panda safety layer, and non-destructive Black Panda harness documentation for openpilot / Sunnypilot.

> [!WARNING]
> **Read this before use.**
> - All code, DBC definitions, safety configs, and experimental harness drafts in this repository are **experimental and for learning, research, and reference only**.
> - Large parts of the refactoring, deduplication, and documentation were **AI-assisted and not fully road-verified**. Scaling factors, offsets, message definitions, or control logic may contain errors or safety hazards.
> - Only **Platform A (`BYD_QIN_PLUS_DMI_21` and Destroyer 05)** has been road-tested as a baseline. **Do not drive on public roads** without verifying every CAN message, safety limit, and disengagement path on a closed course. You assume all risk.

---

## 1. Motivation & Acknowledgments

The goal of OpenBYDBC is simple: **lower the barrier to studying and implementing openpilot control on BYD vehicles** by organizing scattered CAN definitions, safety checks, control logic, and wiring guides into one readable, verifiable repository.

This project stands on the shoulders of giants. Sincere thanks to comma.ai (`openpilot` / `opendbc` / `panda`), Kommu AI ([`kommuai/opendbc`](https://github.com/kommuai/opendbc) and [`kommuai/bukapilot`](https://github.com/kommuai/bukapilot), MIT License — referenced for BYD CAN-FD radar reverse engineering, angle-control safety lessons, and newer BYD platform references, see [docs/KOMMU_REFERENCE_BACKLOG.md](docs/KOMMU_REFERENCE_BACKLOG.md)), and all BYD open-source community contributors for their long-term work on protocol reverse engineering, DBC maintenance, fingerprinting, and vehicle integration.

---

## 2. Vehicle Control Architecture

BYD vehicle control is organized into **4 core modules**, grouped into **3 steering platforms (A / B / C)**:

### Lateral Control (3 Platforms)

| Platform | Control Mode | Core Control Logic | Target Vehicle Families |
| :--- | :--- | :--- | :--- |
| **A (Qin series)** | Torque (`Driver Limited`) | Sends `0xEB` torque commands (max `±1000`). Uses Panda `fwd_transform` on Bus `2 -> 0` to overwrite payload, preserve stock counter, and recompute checksum. Uses `0x316` for cluster LKA status. | Qin PLUS DM-i 21, Destroyer 05 (road-tested) |
| **B (Han / Tang / Song / Yuan)** | Torque (`Motor Limited`) | Blocks stock MPC `0x316` and resends torque commands from OP (max `±300`). Spoofs `0x318` back to MPC to prevent EPS/MPC DTCs while keeping stock AEB intact. | Han DM/EV, Tang DM/DM-i/DM-p, Song PLUS/PRO DM-i, Yuan PLUS EV |
| **C (Seal / e-Platform 3.0)** | Angle (`Angle Control`) | Blocks stock `0x1E2` and commands target steering angle (`0.1 deg/bit` with speed-scheduled rate limits). Spoofs `0x1FC` back to MPC to prevent DTCs. | Seal 23 / 06 DM-i, Qin L DM-i, Frigate 07 DM-i, Denza D9 |

### Longitudinal Control (2 Modes)

- **Stock ACC Passthrough (default)**: Does not block stock `0x32E`; stock ACC controls following distance and acceleration.
- **OP Longitudinal (`FLAG_LONG_CONTROL`)**: Blocks stock `0x32E` and commands target acceleration (`AccelCmd`), comfort bands (`ComfortBandUpper/Lower`), and jerk bounds with standstill hold and resume. **Transmitting `0x3B0` to spoof steering wheel buttons is strictly forbidden.**

### Panda Hardware Safety Layer (`opendbc/safety/modes/byd.h`)

- **RX Monitoring**: Tracks `0x342` (accelerator/brake pedals), `0x121` (vehicle speed), `0x32D` (cruise engagement), and platform EPS feedback (`0xEA` / `0x318` / `0x1FC`).
- **TX Guards**: Blocks control frames when cruise is inactive; enforces torque/angle caps, `0xEB` frame structure checks, `0x32E` acceleration limit (`raw <= 140`), checksum validation, and a strict TX whitelist.

---

## 3. CAN Message Reference

### Lateral Steering & EPS Feedback

| CAN ID | Message Name | Direction (vs OP) | Platform | Signals & Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `0x0EA` (234) | `STEERING_TORQUE` | RX (Bus 0) | A | Driver torque (`DRIVER_TORQUE`), EPS output torque, active state |
| `0x0EB` (235) | `STEERING_MODULE_LKAS` | TX (Bus 0) | A | Lateral torque command (Panda `fwd_transform` overwrite) |
| `0x11F` (287) | `EPS` / `STEER_MODULE_2` | RX (Bus 0) | A / B / C | Steering wheel angle (`0.1 deg/bit`), angular velocity, driver torque |
| `0x1E2` (482) | `ACC_MPC_STATE_SEAL` / `STEERING_MODULE_ADAS` | TX (Bus 0) / RX (Bus 2) | C / ATTO 3 | Target angle command (`0.1 deg/bit`), rate/torque limits, enable bit |
| `0x1FC` (508) | `ACC_EPS_STATE_SEAL` / `STEERING_TORQUE` | RX (Bus 0) / TX (Bus 2) | C / ATTO 3 | Angle feedback, driver/motor torque, spoofed reply to prevent DTCs |
| `0x316` (790) | `ACC_MPC_STATE` / `LKAS_HUD_ADAS` | TX (Bus 0) / RX (Bus 2) | A / B / C | Platform B torque command (`LKAS_Output`); A/C HUD LKA icons, lanes, TSR |
| `0x318` (792) | `ACC_EPS_STATE` | RX (Bus 0) / TX (Bus 2) | B | Platform B EPS main/driver torque, faults, spoofed reply to prevent DTCs |

### Longitudinal ACC & Radar

| CAN ID | Message Name | Direction (vs OP) | Platform | Signals & Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `0x32D` (813) | `ACC_HUD_ADAS` | RX (Bus 2) | A / B / C | Cruise state (`AccState` / `ACC_CONTROLLABLE_AND_ON`), set speed (`0.5 kph/bit`), gap |
| `0x32E` (814) | `ACC_CMD` | TX (Bus 0) / RX (Bus 2) | A / B / C | Accel command (`ComfortBand/Jerk` variant; official `byd_atto3` uses `DECEL/ACCEL_FACTOR`) |
| `0x32F` (815) | `ACC_AEB` | RX (Bus 2) | A / B / C | Stock AEB counter and status |
| `0x374` (884) | `RADAR_MRR` | RX (Bus 2) | B | Front millimeter-wave radar lead target distance and lateral offset |
| `0x351`–`0x354` | `RADAR_TRACK_351..354` | RX (Bus 1) | B (Han/Tang radar) | External radar multi-object tracks (`byd_tangdm_radar.dbc`) |

### Chassis, Speed & Pedals

| CAN ID | Message Name | Direction (vs OP) | Platform | Signals & Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `0x121` (289) | `CARSPEED` / `ESC` | RX (Bus 0) | A / B / C | Cluster / chassis reference speed |
| `0x122` (290) | `WHEEL_SPEED` | RX (Bus 0) | A / ATTO 3 | Four individual wheel speeds (FL / FR / RL / RR) |
| `0x1F0` (496) | `WHEELSPEED_CLEAN` | RX (Bus 0) | ATTO 3 (e3.0) | Filtered vehicle speed (`0.1 kph/bit`) |
| `0x220` (544) | `BRAKE_APPLIED` | RX (Bus 0) | A | Qin brake applied status |
| `0x222` (546) | `YAW_RATE` | RX (Bus 0) | A / B / C | Bosch ESP yaw rate and offset (`rad/s`) |
| `0x223` (547) | `AXAY` | RX (Bus 0) | A / B / C | Bosch ESP longitudinal/lateral accel and offset (`m/s²`) |
| `0x242` (578) | `DRIVE_STATE` | RX (Bus 0) | A / B / C | Gear (P / R / N / D), brake switch, raw throttle |
| `0x342` (834) | `PEDAL` | RX (Bus 0) | A / B / C | Accelerator and brake pedal percentages (`0–100%`) |

### Body, Stalks, Buttons & BSM

| CAN ID | Message Name | Direction (vs OP) | Platform | Signals & Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `0x055` (85) | `EPB` | RX (Bus 0) | A / B / C | Electronic parking brake status |
| `0x12D` (301) | `BCM` | RX (Bus 0) | B / C | Door/trunk switches, seatbelts, brake lights |
| `0x133` (307) | `STALKS` | RX (Bus 0) | A / B / C | Turn signals, headlights, high beams |
| `0x294` (660) | `METER_CLUSTER` / `BELT` | RX (Bus 0) | A / B / C | Cluster seatbelt and door status |
| `0x3B0` (944) | `PCM_BUTTONS` | RX (Bus 0) | A / B / C | Steering wheel cruise/gap/cancel buttons (**read-only, TX forbidden**) |
| `0x418` (1048) | `BSM` / `BSD_RADAR` | RX (Bus 0) | A / B / C | Left/right blind-spot proximity alerts |

---

## 4. Branches & Compatibility with comma.ai openpilot 1.0

Directory layout, DBC structure, and Panda safety architecture align with `opendbc`, maintained across two tracks:

- **`main` / `release/openbydbc` (current branch)**: Targets **Sunnypilot 1.0**. Retains 3 intentional differences from stock upstream openpilot 1.0:
  1. **Sunnypilot hooks**: `carstate.py`, `carcontroller.py`, and `radar_interface.py` retain `CP_SP`, `ret_sp`, and MADS button fields.
  2. **`cereal` dependency**: A few `messaging.SubMaster` calls remain inside `carstate.py` / `carcontroller.py` (stock `opendbc` prohibits `cereal`).
  3. **Qin A-platform `fwd_transform` and env flags**: Uses Panda `fwd_transform` for counter continuity on Qin and retains optional `os.getenv` debug flags.
- **`upstream-op1.0` branch**: Targets **stock comma.ai openpilot 1.0 / standalone `opendbc`**, with all Sunnypilot hooks and `cereal`/`SubMaster` dependencies stripped and enforced by Layer 6 of `tests/test_cross_verify.py`.

---

## 5. Supported Vehicles (17 Unique Configs)

All entries below have unique, non-duplicated CAN fingerprints (full details in [MODELS.md](MODELS.md)).

| Platform | Vehicle ID (`CAR`) | Protocol & DBC | Limit / Forwarding | Status |
| :--- | :--- | :--- | :--- | :--- |
| A | `BYD_QIN_PLUS_DMI_21` (incl. Destroyer 05) | `0xEA/0xEB` (`byd_qzj05.dbc`) | Torque `±1000` / `fwd_transform` | Road-tested (baseline) |
| B | `BYD_HAN_DM_20` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (73) |
| B | `BYD_HAN_EV_20` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (128) |
| B | `BYD_TANG_DM` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (192) |
| B | `BYD_TANG_DMI` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (174) |
| B | `BYD_TANG_DMP` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (183) |
| B | `BYD_SONG_PLUS_DMI_21` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (103/105) |
| B | `BYD_SONG_PLUS_DMI_22` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (205) |
| B | `BYD_SONG_PLUS_DMI_23` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (204) |
| B | `BYD_SONG_PRO_DMI` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (101) |
| B | `BYD_YUAN_PLUS_EV` | `0x316/0x318` (`byd_generic_pt.dbc`) | Torque `±300` / intercept & resend | Unique FP (91) |
| C | `BYD_SEAL_23` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | Angle (`±3.0 Nm`) / intercept & resend | Unique FP (78) |
| C | `BYD_SEAL_06_DMI` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | Angle (`±3.0 Nm`) / intercept & resend | Unique FP (131) |
| C | `BYD_QIN_L_DMI` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | Angle (`±3.0 Nm`) / intercept & resend | Unique FP (130) |
| C | `BYD_FRIGATE_07_DMI` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | Angle (`±3.0 Nm`) / intercept & resend | Unique FP (87) |
| C | `BYD_TENGSHI_D9_22` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | Angle (`±3.0 Nm`) / intercept & resend | Unique FP (96) |
| C | `BYD_TENGSHI_D9_24` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | Angle (`±3.0 Nm`) / intercept & resend | Unique FP (92) |

> `Unique FP (N)` denotes the count of deduplicated CAN message IDs in that model's fingerprint. Only Platform A (`BYD_QIN_PLUS_DMI_21` and Destroyer 05) is road-tested; the 16 B/C platform configs are verified offline and await closed-course testing.

---

## 6. Non-Destructive Hardware Harnesses (`harness/`)

Wiring guides (in Chinese), official Molex `CON2` 26-pin + `CON1` 5-pin mappings, and `3200×1860` diagrams are generated from a single verified Python source of truth ([generate_harness_diagrams.py](harness/scripts/generate_harness_diagrams.py)). Start with the connector-family index in **[harness/README.md](harness/README.md)** (grouped into 3 physical connector families so owners can identify their harness by plug color and pin count in 5 seconds), and see [HARNESS_DEV_DOC.md](harness/HARNESS_DEV_DOC.md) for normalization rules and audit history.

| Family | Vehicle & Konik Ref | Connector & Default Jumper | Status | Guide & Diagram |
| :--- | :--- | :--- | :--- | :--- |
| **A: Black 8-pin (Merc./TE)** | **Han DM/EV (20–21)** (`BYD-1`) | 8-pin (`A0255458826` / `0495450828`), `3↔5` | Experimental draft (verify key-off 0V) | [Guide](harness/han_20_21_8pin_openpilot.md) · [Diagram](harness/汉_20_21款_8针_黑熊完整接线图_实验版.png) |
| **A: Black 8-pin (Merc./TE)** | **Yuan PLUS / ATTO 3** (`BYD-2`) | 8-pin (same shell as Han, **different pinout!**), `3↔5` | Experimental draft (dual-source verified) | [Guide](harness/yuan_plus_atto3_8pin_openpilot.md) · [Diagram](harness/元PLUS_ATTO3_8针_黑熊完整接线图_实验版.png) |
| **B: White TE TH/.025** | **Song PLUS DM-i (23)** (`BYD-4`) | 8-pin (`TE 1376352-1` / `1565804-2`), `23↔25` | Experimental draft (verify `Wakeup` / `KL15` / resistance) | [Guide](harness/song_plus_dmi_23_8pin_openpilot.md) · [Diagram](harness/宋PLUS_DMi_23款_8针_黑熊完整接线图_实验版.png) |
| **B: White TE TH/.025** | **Qin PLUS DM-i (2021)** (`BYD-5`) | 12-pin (`TE 1318774-1` / `1565894-1`), `23↔25` | Verified baseline (0-solder) | [Guide](harness/plus_dm_i_openpilot.md) · [Diagram](harness/秦PLUS_DMi_黑熊完整接线图_最终版.png) |
| **B: White TE TH/.025** | **Tang (21–23) / Song Pro (22–24)** (`BYD-6`) | 16-pin (`TE 1318386-1` / `1473410-1`), `3↔5` | Experimental draft (dual CAN1 options) | [Guide](harness/tang_songpro_16pin_openpilot.md) · [Diagram](harness/唐_宋Pro_16针_黑熊完整接线图_实验版.png) |
| **C: Black/Gray 12-pin MQS** | **Pending attribution** (`BYD-3`) | 12-pin MQS (`8E0972112A`), `23↔25` | Logged, awaiting vehicle verification | [Dev Doc](harness/HARNESS_DEV_DOC.md) |

> Always verify vehicle-side and camera-side CAN termination resistance (`3↔5` vs `23↔25`) and complete the multimeter 3-step check before powering any experimental harness.

---

## 7. Repository Layout & Offline Self-Checks

- `opendbc/car/byd/`: A/B/C platform control logic and 17 unique vehicle configs
- `opendbc/dbc/`: 3 main DBC families (`byd_qzj05.dbc`, `byd_generic_pt.dbc`, official `byd_atto3.dbc`), 1 legacy radar DBC (`byd_tangdm_radar.dbc`), 2 generated CAN-FD radar DBCs (`byd_radar_fd.dbc`, `byd_radar_seal6_fd.dbc` via `opendbc/dbc/generator/byd/byd_radar_fd.py`), and modular generator (`opendbc/dbc/generator/byd/`)
- `docs/KOMMU_REFERENCE_BACKLOG.md`: Cross-reference backlog and safety red-line notes against `kommuai/opendbc`
- `opendbc/safety/modes/byd.h` & `opendbc/safety/tests/`: Panda safety layer and compiled C unit tests
- `harness/`: Wiring guides, `3200×1860` diagrams, development spec, and single-source validator/renderer script
- `tests/` & `.github/workflows/ci.yml`: 9 automated offline/CI checks (offline pass **does not** mean road-ready)

```bash
python3 -m py_compile opendbc/car/byd/*.py
python3 tests/test_qin_regression.py
python3 tests/test_dbc_signals.py
python3 tests/test_fingerprints.py
python3 opendbc/safety/tests/test_byd.py
cc -Wall -Wextra -Werror -I. -Iopendbc/safety/tests/mock_include \
  opendbc/safety/tests/test_byd_c_harness.c -o /tmp/test_byd_c_harness && /tmp/test_byd_c_harness
python3 tests/test_cross_verify.py
python3 tests/test_e2e_closed_loop.py
python3 tests/test_controller_state_machine.py
python3 opendbc/dbc/generator/byd/generate.py --check
python3 tests/test_radar_canfd.py
python3 harness/scripts/generate_harness_diagrams.py --validate-only --verify-md
```

---

## 8. License & Contributing

Released under the [MIT License](LICENSE). Contributions, corrections, and real-vehicle verification logs are welcome — see [CONTRIBUTING.md](CONTRIBUTING.md) and [MODELS.md](MODELS.md).
