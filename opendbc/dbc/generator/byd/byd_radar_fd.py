#!/usr/bin/env python3
"""CAN-FD front radar DBC generator for newer BYD platforms.

Derived from MIT-licensed kommuai/opendbc (opendbc/dbc/generator/byd/byd_radar.py)
with signal physical bounds tightened to match exact bit-widths:
  - byd_radar_fd.dbc       (0x280..0x289, 10x64B frames)
  - byd_radar_seal6_fd.dbc (0x670..0x67F, 16x64B frames + 0x64E/0x66F status)

Usage:
  Called by opendbc/dbc/generator/byd/generate.py (and verified by --check).
"""

_HEADER = """VERSION ""

NS_ :
\tNS_DESC_
\tCM_
\tBA_DEF_
\tBA_
\tVAL_
\tCAT_DEF_
\tCAT_
\tFILTER
\tBA_DEF_DEF_
\tEV_DATA_
\tENVVAR_DATA_
\tSGTYPE_
\tSGTYPE_VAL_
\tBA_DEF_SGTYPE_
\tBA_SGTYPE_
\tSIG_TYPE_REF_
\tVAL_TABLE_
\tSIG_GROUP_
\tSIG_VALTYPE_
\tSIGTYPE_VALTYPE_
\tBO_TX_BU_
\tBA_DEF_REL_
\tBA_REL_
\tBA_DEF_DEF_REL_
\tBU_SG_REL_
\tBU_EV_REL_
\tBU_BO_REL_
\tSG_MUL_VAL_

BS_:

BU_: RADAR
"""

_LEGACY_SIGNALS = """ SG_ COUNTER12_1 : 0|12@1+ (1,0) [0|4095] "" XXX
 SG_ TRACK_ID : 16|8@1+ (1,0) [0|255] "" XXX
 SG_ LEAD_VALID_COUNTER : 39|24@0+ (1,0) [0|16777215] "" XXX
 SG_ LONG_DIST_ALT : 71|16@0+ (0.01,0) [0|655.35] "m" XXX
 SG_ LAT_DIST_ALT : 80|15@0- (0.01,0) [-163.84|163.83] "m" XXX
 SG_ VALID_COUNTER : 159|11@0+ (1,0) [0|2047] "" XXX
 SG_ UNKNOWN : 164|16@0- (1,0) [-32768|32767] "" XXX
 SG_ LONG_DIST : 194|16@0+ (0.01,0) [0|655.35] "m" XXX
 SG_ LAT_DIST : 210|15@0- (0.01,0) [-163.84|163.83] "m" XXX
 SG_ COUNTER12_2 : 256|12@1+ (1,0) [0|4095] "" XXX
 SG_ CONFIDENCE : 273|25@0+ (2.98023233e-8,0) [0|1] "" XXX
 SG_ ALEAD : 365|13@0- (0.01,0) [-40.96|40.95] "m/s2" XXX
 SG_ VLEAD : 368|15@0- (0.01,0) [-163.84|163.83] "m/s" XXX
 SG_ LAT_RELATED : 413|15@0- (0.01,0) [-163.84|163.83] "" XXX"""

_SEAL6_SIGNALS = """ SG_ SCAN_INDEX : 0|16@1+ (1,0) [0|65535] "" XXX
 SG_ TRACK_ID : 32|8@1+ (1,0) [0|255] "" XXX
 SG_ LONG_DIST : 64|16@1+ (0.01,0) [0|655.35] "m" XXX
 SG_ VLEAD_KPH : 112|16@1+ (0.01,0) [0|655.35] "kph" XXX
 SG_ LAT_DIST : 240|16@1- (0.01,0) [-327.68|327.67] "m" XXX"""


def generate() -> dict[str, str]:
  """Return generated CAN-FD radar DBC contents keyed by filename."""
  legacy = _HEADER + "\n"
  for i in range(10):
    legacy += f"BO_ {0x280 + i} RADAR_TRACK_{i:02d}: 64 RADAR\n{_LEGACY_SIGNALS}\n\n"

  seal6 = (
    _HEADER
    + "\n"
    + "BO_ 1614 RADAR_STATUS_A: 8 RADAR\n"
    + ' SG_ SCAN_INDEX : 0|8@1+ (1,0) [0|255] "" XXX\n\n'
    + "BO_ 1647 RADAR_STATUS_B: 16 RADAR\n"
    + ' SG_ STATUS_INDEX : 0|8@1+ (1,0) [0|255] "" XXX\n\n'
  )
  for i in range(16):
    seal6 += f"BO_ {0x670 + i} RADAR_TRACK_{i:02d}: 64 RADAR\n{_SEAL6_SIGNALS}\n\n"

  return {
    "byd_radar_fd.dbc": legacy.rstrip() + "\n",
    "byd_radar_seal6_fd.dbc": seal6.rstrip() + "\n",
  }
