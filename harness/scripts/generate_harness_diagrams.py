#!/usr/bin/env python3
"""Single-source-of-truth validator and 3200x1860 PNG diagram generator
for BYD Black Panda (CON2 26-pin + CON1 5-pin) T-harnesses.

Usage:
  python3 generate_harness_diagrams.py --validate-only
  python3 generate_harness_diagrams.py --verify-md
  python3 generate_harness_diagrams.py --verify-md --render
"""

from __future__ import annotations

import argparse
import html
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Tuple

HARNESS_DIR = Path(__file__).resolve().parent.parent
CHROME_BIN = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"

# Official Black Panda CON2 truth table from 黑熊主板原理图_Sheet1.pdf
CON2_OFFICIAL_NETS: Dict[int, str] = {
    1: "POWER_GND",
    2: "IGN",
    3: "CAN0_TERM_H",
    4: "CAN0_H",
    5: "CAN0_TERM_R1_1",
    6: "CAN0_L",
    7: "PT_7_21",
    8: "CAN1_H",
    9: "PT_9_19",
    10: "CAN1_L",
    11: "PT_11_17",
    12: "POWER_+12V",
    13: "PT_13_15",
    14: "POWER_+12V",
    15: "PT_13_15",
    16: "IGN",
    17: "PT_11_17",
    18: "CAN1_H",
    19: "PT_9_19",
    20: "CAN1_L",
    21: "PT_7_21",
    22: "CAN2_H",
    23: "CAN2_TERM_L_R7",
    24: "CAN2_L",
    25: "CAN2_TERM_R8",
    26: "POWER_GND",
}

COLORS = {
    "can_h": "#1b8a4b",   # 绿 = 底盘 H (CAN0_H / CAN2_H)
    "can_l": "#d97706",   # 橙/黄 = 底盘 L (CAN0_L / CAN2_L) & 终端电阻短接
    "can1_h": "#2563eb",  # 蓝 = 私有/雷达 CAN1_H
    "can1_l": "#475569",  # 灰 = 私有/雷达 CAN1_L
    "ign": "#c026d3",     # 粉紫 = IGN / IG1 / Wakeup
    "gnd": "#1e293b",     # 黑 = GND
    "p12v": "#dc2626",    # 红 = +12V / KL15
    "empty": "#94a3b8",
}

COLOR_BG = {
    "can_h": "#ecfdf5",
    "can_l": "#fffbeb",
    "can1_h": "#eff6ff",
    "can1_l": "#f1f5f9",
    "ign": "#fdf4ff",
    "gnd": "#f1f5f9",
    "p12v": "#fef2f2",
    "empty": "#f8fafc",
}


def get_specs() -> List[dict]:
    return [
        # 1. 21-23 唐 / 22-24 宋 Pro (16-pin 2x8)
        {
            "id": "tang_songpro_16pin",
            "title": "21–23 唐 / 22–24 宋 Pro 16 针 ↔ 黑熊 26 针 CON2 & 5pin CON1 接线图",
            "badges": ["B类·白壳TE 16针 (BYD-6)", "实验版 · 双 CAN1 · 默认 3↔5"],
            "source_note": "依据：16针手绘+实拍 + Konik BYD-6 (TE 1318386-1 / 1473410-1) & 黑熊原理图",
            "md_file": "tang_songpro_16pin_openpilot.md",
            "png_file": "唐_宋Pro_16针_黑熊完整接线图_实验版.png",
            "car_conn": {
                "title": "CAR 端 16 针公头（TE 1473410-1 · 车身侧）",
                "subtitle": "背面出线视角（卡槽朝上，注意 TE 反序印字，以对插核孔为准）",
                "latch_label": "▲ 卡槽朝上",
                "rows": 2,
                "cols": 8,
                "layout": [
                    [(1, "IG1", "ign"), (2, "公CAN+", "can_h"), (3, "公CAN-", "can_l"), (4, "空", "empty"),
                     (5, "GND", "gnd"), (6, "空", "empty"), (7, "空", "empty"), (8, "空", "empty")],
                    [(9, "空", "empty"), (10, "私CAN+", "can1_h"), (11, "私CAN-", "can1_l"), (12, "空", "empty"),
                     (13, "空", "empty"), (14, "空", "empty"), (15, "空", "empty"), (16, "空", "empty")],
                ],
                "mate_pairs": [(1, 8), (2, 7), (3, 6), (5, 4), (10, 15), (11, 14)],
            },
            "mpc_conn": {
                "title": "MPC 端 16 针母头（TE 1318386-1 · 摄像头侧）",
                "subtitle": "背面出线视角（压嘴朝上，与 CAR 镜像）",
                "latch_label": "▲ 压嘴朝上",
                "rows": 2,
                "cols": 8,
                "layout": [
                    [(1, "空", "empty"), (2, "空", "empty"), (3, "空", "empty"), (4, "GND", "gnd"),
                     (5, "空", "empty"), (6, "公CAN-", "can_l"), (7, "公CAN+", "can_h"), (8, "IG1", "ign")],
                    [(9, "空", "empty"), (10, "空", "empty"), (11, "空", "empty"), (12, "空", "empty"),
                     (13, "空", "empty"), (14, "私CAN-", "can1_l"), (15, "私CAN+", "can1_h"), (16, "空", "empty")],
                ],
            },
            "wires": [
                {"side": "car", "pin": 5, "con2": 1, "color": "gnd", "top_bypass": True, "label": "CAR 5脚(GND) 直连 1脚 ↔ 板内直通 26脚"},
                {"side": "car", "pin": 1, "con2": 2, "color": "ign"},
                {"side": "car", "pin": 2, "con2": 4, "color": "can_h"},
                {"side": "car", "pin": 3, "con2": 6, "color": "can_l"},
                {"side": "car", "pin": 10, "con2": 8, "color": "can1_h", "dashed": False},
                {"side": "car", "pin": 11, "con2": 10, "color": "can1_l", "dashed": False},
                {"side": "mpc", "pin": 8, "con2": 16, "color": "ign"},
                {"side": "mpc", "pin": 15, "con2": 18, "color": "can1_h", "dashed": False},
                {"side": "mpc", "pin": 14, "con2": 20, "color": "can1_l", "dashed": False},
                {"side": "mpc", "pin": 7, "con2": 22, "color": "can_h"},
                {"side": "mpc", "pin": 6, "con2": 24, "color": "can_l"},
                {"side": "mpc", "pin": 4, "con2": 26, "color": "gnd"},
            ],
            "term_3_5": {
                "shorted": True,
                "title": "3–5 脚短接（默认）",
                "lines": [
                    "手绘/实拍与 BYD-6 均短接 3↔5",
                    "并入 R1_1 (120Ω) 供车身侧 CAN0",
                    "※ 若实测车身≈60Ω且镜头∞",
                    "   则改为断开 3/5、短接 23/25",
                ],
            },
            "term_23_25": {
                "shorted": False,
                "title": "23/25 脚留空（默认）",
                "lines": [
                    "手绘/实拍与 BYD-6 默认未短 23/25",
                    "K1 吸合后板载 R7 (120Ω) 常驻",
                    "※ 实测镜头无内阻(∞)时短接",
                    "   R7 // R8 = 60Ω",
                ],
            },
            "mid_box": {
                "title": "CAN1（私 CAN / 雷达）双方案 & 供电说明",
                "border": "#2563eb",
                "bg": "#f8fbff",
                "title_color": "#1d4ed8",
                "lines": [
                    "• 方案一（0 焊点监听版 · 如图实线）：",
                    "  CAR 10/11 → 8/10，MPC 15/14 → 18/20，板内直通监听",
                    "• 方案二（实拍夹线雷达版）：",
                    "  CAR 10↔MPC 15、CAR 11↔MPC 14 在线束内直连回流；",
                    "  18/20 留空，黑熊 8/10 拉红黑线夹前向毫米波雷达",
                    "• +12V 常电（12/14 脚）：方案 A（仅黑熊）留空；",
                    "  方案 B（黑熊带主机）接保险丝余量充足的常电",
                    "• 纠错提醒：原手绘 B+/VCC 统一修正为 IG1/IGN；",
                    "  原手绘顺排 24↔25 换算官方实为 3↔5",
                ],
            },
            "legend_extra": "蓝/灰实线为方案一（板内直通监听）；方案二请将私CAN公母直连回流，8/10改接雷达",
            "table_rows": [
                ("1 脚", "POWER_GND", "CAR 5 脚", "1 对 1 直压；板内 1↔26 直通"),
                ("2 脚", "IGN", "CAR 1 脚（IG1）", "修正原标 B+；经 CR1 供电，板内 2↔16"),
                ("3 / 5 脚", "CAN0 电阻", "默认短接", "并入 R1_1(120Ω)；车身 60Ω 则断开"),
                ("4 脚", "CAN0_H", "CAR 2 脚（公CAN+）", "必须断开（不可通 MPC 7 脚）"),
                ("6 脚", "CAN0_L", "CAR 3 脚（公CAN-）", "必须断开（不可通 MPC 6 脚）"),
                ("8 / 10 脚", "CAN1_H / L", "方案一 CAR 10/11", "方案二改拉红黑线夹前向雷达（Bus 1）"),
                ("12 / 14 脚", "POWER_+12V", "可选 / 留空", "仅黑熊留空；带主机另接常电（待查保险丝）"),
                ("16 脚", "IGN", "MPC 8 脚（IG1）", "修正原标 VCC；经 2↔16 给摄像头供 IG1"),
                ("18 / 20 脚", "CAN1_H / L", "方案一 MPC 15/14", "方案二留空（CAR 10/11 直连 MPC 15/14）"),
                ("22 脚", "CAN2_H", "MPC 7 脚（公CAN+）", "必须断开（不可通 CAR 2 脚）"),
                ("24 脚", "CAN2_L", "MPC 6 脚（公CAN-）", "必须断开（不可通 CAR 3 脚）"),
                ("26 脚", "POWER_GND", "MPC 4 脚", "1 对 1 直压；经 1↔26 给摄像头共地"),
                ("23 / 25 脚", "CAN2 电阻", "默认留空", "若实测镜头∞且车身 60Ω 则改为短接"),
                ("7~21 奇", "板内直通", "全部留空", "7-21 / 9-19 / 11-17 / 13-15 备用"),
            ],
            "md_checks": {
                1: "5", 2: "1", 4: "2", 6: "3", 8: "10", 10: "11",
                16: "8", 18: "15", 20: "14", 22: "7", 24: "6", 26: "4",
            },
            "multimeter_steps": [
                ("① 绝缘防短", "未插黑熊/未插车时，测 12/14(+12V)、2/16(IGN) 对 1/26(GND) 阻值 → 必须无穷大（不蜂鸣）。"),
                ("② 底盘断开", "CAR 2↔MPC 7、CAR 3↔MPC 6 必须完全不导通；2/3 唯一通 4/6，7/6 唯一通 22/24。"),
                ("③ 导通与阻值", "核对 1↔CAR5、2↔CAR1、16↔MPC8、26↔MPC4；确认 3↔5 短接(0Ω)、23↔25 断开；实测车身 2↔3 与镜头 7↔6 阻值终判终端电阻；插黑熊(断电)复测直通；上电插主机前实测 CON1 4脚=5V、5脚=12V。"),
            ],
            "safety_banner": [
                "1. 原手绘顺排号 1..13/14..26 严禁直用，压线必须以胶壳 1 号脚三角标与 PCB 丝印为准，谨防奇偶排压反！",
                "2. 原手绘 24↔25 短接换算官方为 3↔5（车身侧），若实测车身 60Ω 且镜头 ∞ 必须改短 23↔25。",
                "3. 方案 A（不接 12/14）上电后 CON1 5脚仍带 12V，不用务必退针或热缩绝缘！",
                "4. TE 1473410-1 印字与母壳反序（5↔印4/1↔印8/2↔印7/3↔印6），必对插核孔；各年款 16 针与 IG1 保险丝待实车核对。",
            ],
        },
        # 2. 20-21 款汉 DM/EV (8-pin 2x4, TE 1-1670456-2 / Merc. 049540828)
        {
            "id": "han_20_21_8pin",
            "title": "20–21 款汉 DM/EV 8 针 ↔ 黑熊 26 针 CON2 & 5pin CON1 接线图",
            "badges": ["A类·黑壳8针 (BYD-1) · 严禁与元PLUS混用", "实验版 · 默认 3↔5 · 待测熄火0V"],
            "source_note": "依据：han.20-21.pdf + Konik BYD-1 (Merc. A0255458826 / 0495450828) & 黑熊原理图",
            "md_file": "han_20_21_8pin_openpilot.md",
            "png_file": "汉_20_21款_8针_黑熊完整接线图_实验版.png",
            "car_conn": {
                "title": "CAR 端 8 针公头（Merc. 0495450828 · 车身侧）",
                "subtitle": "统一背面出线视角（卡扣朝上，旧PDF简写049540828）",
                "latch_label": "▲ 卡扣朝上",
                "rows": 2,
                "cols": 4,
                "layout": [
                    [(1, "GND", "gnd"), (2, "公CAN-", "can_l"), (3, "公CAN+★", "can_h"), (4, "IG1/B+!", "ign")],
                    [(5, "空", "empty"), (6, "空", "empty"), (7, "私CAN-", "can1_l"), (8, "私CAN+", "can1_h")],
                ],
                "mate_pairs": [(1, 1), (2, 2), (3, 3), (4, 4), (7, 7), (8, 8)],
            },
            "mpc_conn": {
                "title": "MPC 端 8 针母头（Merc. A0255458826 · 摄像头侧）",
                "subtitle": "等效 TE 1-1670456-2 · 背面出线视角（卡扣朝上，与 CAR 镜像）",
                "latch_label": "▲ 卡扣朝上",
                "rows": 2,
                "cols": 4,
                "layout": [
                    [(4, "IG1/VCC!", "ign"), (3, "公CAN+★", "can_h"), (2, "公CAN-", "can_l"), (1, "GND", "gnd")],
                    [(8, "私CAN+", "can1_h"), (7, "私CAN-", "can1_l"), (6, "空", "empty"), (5, "空", "empty")],
                ],
            },
            "wires": [
                {"side": "car", "pin": 1, "con2": 1, "color": "gnd", "top_bypass": True, "label": "CAR 1脚(GND) 直连 1脚 ↔ 板内直通 26脚"},
                {"side": "car", "pin": 4, "con2": 2, "color": "ign"},
                {"side": "car", "pin": 3, "con2": 4, "color": "can_h"},
                {"side": "car", "pin": 2, "con2": 6, "color": "can_l"},
                {"side": "car", "pin": 8, "con2": 8, "color": "can1_h", "dashed": True},
                {"side": "car", "pin": 7, "con2": 10, "color": "can1_l", "dashed": True},
                {"side": "mpc", "pin": 4, "con2": 16, "color": "ign"},
                {"side": "mpc", "pin": 8, "con2": 18, "color": "can1_h", "dashed": True},
                {"side": "mpc", "pin": 7, "con2": 20, "color": "can1_l", "dashed": True},
                {"side": "mpc", "pin": 3, "con2": 22, "color": "can_h"},
                {"side": "mpc", "pin": 2, "con2": 24, "color": "can_l"},
                {"side": "mpc", "pin": 1, "con2": 26, "color": "gnd"},
            ],
            "term_3_5": {
                "shorted": True,
                "title": "3–5 脚短接（默认）",
                "lines": [
                    "PDF 与 BYD-1 均短接官方 3↔5",
                    "并入 R1_1 (120Ω) 供车身侧 CAN0",
                    "※ 若实测车身≈60Ω且镜头∞",
                    "   则改为断开 3/5、短接 23/25",
                ],
            },
            "term_23_25": {
                "shorted": False,
                "title": "23/25 脚留空（默认）",
                "lines": [
                    "PDF 与 BYD-1 默认未短 23/25",
                    "K1 吸合后板载 R7 (120Ω) 常驻",
                    "※ 实测镜头无内阻(∞)时短接",
                    "   R7 // R8 = 60Ω",
                ],
            },
            "mid_box": {
                "title": "单独注明（#6 旧图笔误 & #7 供电警示）",
                "border": "#dc2626",
                "bg": "#fef2f2",
                "title_color": "#b91c1c",
                "lines": [
                    "★ #6 旧图 5 脚笔误（已由 PDF 修正为 3 脚）：",
                    "  旧版 20汉.jpg 右侧 CAR 端曾将 CAN0+ 误标为 5 脚；",
                    "  PDF 已证实两侧正确脚号均为 3 脚（5/6 为空脚）。",
                    "  切勿压到 5 脚，上车前必测 2↔3 阻值复验！",
                    "! #7 供电语义 B+ / VCC 必测警示：",
                    "  PDF 原图 4 脚仍标 B+ / VCC 并接黑熊 2/16 (IGN)。",
                    "  熄火锁车后必测 4 脚对地 = 0V（确认为 IG1 开关电），",
                    "  否则常电会导致无法休眠并亏电！",
                    "• 虚线 7/8 脚：PDF 标 CAN1 (Radar): Optional（可选接）",
                ],
            },
            "legend_extra": "虚线蓝/灰为 CAN1（Radar 可选接）；★=修正旧图5脚笔误；!=必测熄火0V",
            "table_rows": [
                ("1 脚", "POWER_GND", "CAR 1 脚", "1 对 1 直压；板内 1↔26 直通"),
                ("2 脚", "IGN", "CAR 4 脚（标 B+!）", "单独注明 #7：必测熄火锁车对地 0V"),
                ("3 / 5 脚", "CAN0 电阻", "默认短接", "并入 R1_1(120Ω)；车身 60Ω 则断开"),
                ("4 脚", "CAN0_H", "CAR 3 脚（CAN0+★）", "单独注明 #6：旧图误标 5 脚，已证实 3 脚"),
                ("6 脚", "CAN0_L", "CAR 2 脚（CAN0-）", "必须断开（不可通 MPC 2 脚）"),
                ("8 / 10 脚", "CAN1_H / L", "CAR 8/7 脚（可选）", "PDF 标 CAN1 (Radar): Optional"),
                ("12 / 14 脚", "POWER_+12V", "可选 / 留空", "仅黑熊留空；带主机另接常电（待查保险丝）"),
                ("16 脚", "IGN", "MPC 4 脚（标 VCC!）", "单独注明 #7：经 2↔16 给摄像头供 IG1"),
                ("18 / 20 脚", "CAN1_H / L", "MPC 8/7 脚（可选）", "与 8/10 组成板内直通监听（可选）"),
                ("22 脚", "CAN2_H", "MPC 3 脚（CAN2+★）", "必须断开（不可通 CAR 3 脚）"),
                ("24 脚", "CAN2_L", "MPC 2 脚（CAN2-）", "必须断开（不可通 CAR 2 脚）"),
                ("26 脚", "POWER_GND", "MPC 1 脚", "1 对 1 直压；经 1↔26 给摄像头共地"),
                ("23 / 25 脚", "CAN2 电阻", "默认留空", "若实测镜头∞且车身 60Ω 则改为短接"),
                ("7~21 奇", "板内直通", "全部留空", "7-21 / 9-19 / 11-17 / 13-15 备用"),
            ],
            "md_checks": {
                1: "1", 2: "4", 4: "3", 6: "2", 8: "8", 10: "7",
                16: "4", 18: "8", 20: "7", 22: "3", 24: "2", 26: "1",
            },
            "multimeter_steps": [
                ("① 绝缘防短", "未插黑熊/未插车时，测 12/14(+12V)、2/16(IGN) 对 1/26(GND) 阻值 → 必须无穷大（不蜂鸣）。"),
                ("② 底盘与笔误", "CAR 3↔MPC 3、CAR 2↔MPC 2 必须完全不导通；拔原车插头实测 CAR 2↔3（必有 60Ω/120Ω），复核 5/6 为空脚。"),
                ("③ 熄火0V与电压", "熄火锁车后测原车 4 脚对地 = 0V（排除常电 B+）；测 3↔5 短接(0Ω)、23↔25 断开；实测车身与镜头阻值终判终端电阻；上电插主机前实测 CON1 4脚=5V、5脚=12V。"),
            ],
            "safety_banner": [
                "1. 【单独注明 #6】旧图 20汉.jpg 曾将 CAR CAN0+ 误标为 5 脚，PDF 证实正确为 3 脚（5/6 为空脚），切勿压错！",
                "2. 【单独注明 #7】PDF 原图 4 脚仍标 B+/VCC，上车前必测熄火锁车对地 0V，谨防常电导致无法休眠亏电！",
                "3. PDF 插座红字位于插接面，与 501646-2600 母壳背面左右镜像，压线必以胶壳 1 号脚三角标为准。",
                "4. 【严禁混用】与元 PLUS(BYD-2) 同胶壳但线序完全不同，切勿互插！方案 A 上电后 CON1 5脚带 12V，不用务必退针绝缘。",
            ],
        },
        # 3. 23 款宋 PLUS DM-i (8-pin 2x4 vertical, confirmed with Konik BYD-4)
        {
            "id": "song_plus_dmi_23_8pin",
            "title": "23 款宋 PLUS DM-i 8 针 ↔ 黑熊 26 针 CON2 & 5pin CON1 接线图",
            "badges": ["B类·白壳TE 8针 (BYD-4)", "实验版 · 默认 23↔25 · 注意TE反序印字"],
            "source_note": "依据：23款宋PLUS草图 + Konik BYD-4 (TE 1376352-1 / 1565804-2) & 黑熊原理图",
            "md_file": "song_plus_dmi_23_8pin_openpilot.md",
            "png_file": "宋PLUS_DMi_23款_8针_黑熊完整接线图_实验版.png",
            "car_conn": {
                "title": "公头 CAR（大护套 TE 1565804-2 · 车身侧 / CAN0）",
                "subtitle": "草图 1-8 映射（原厂 TE 公壳反序印字见中框，以对插孔位为准）",
                "latch_label": "大护套 · 车身侧",
                "rows": 4,
                "cols": 2,
                "layout": [
                    [(5, "KL15(印8)", "p12v"), (1, "Heater空(4)", "empty")],
                    [(6, "CAN1H空(7)", "empty"), (2, "CAN1L空(3)", "empty")],
                    [(7, "CAN0H(印6)", "can_h"), (3, "CAN0L(印2)", "can_l")],
                    [(8, "GND(印5)", "gnd"), (4, "Wakeup(印1)", "ign")],
                ],
                "mate_pairs": [(1, 1), (2, 2), (3, 3), (4, 4), (5, 5), (6, 6), (7, 7), (8, 8)],
            },
            "mpc_conn": {
                "title": "母头 MPC（小插头 TE 1376352-1 · 摄像头侧 / CAN2）",
                "subtitle": "实物为 2×4 横排，本图按原草图竖排（与本体 1-8 脚号一致）",
                "latch_label": "小插头 · 摄像头侧",
                "rows": 4,
                "cols": 2,
                "layout": [
                    [(1, "Heater预留", "empty"), (5, "KL15电源", "p12v")],
                    [(2, "CAN1_L预留", "empty"), (6, "CAN1_H预留", "empty")],
                    [(3, "CAN0_L", "can_l"), (7, "CAN0_H", "can_h")],
                    [(4, "Wakeup", "ign"), (8, "GND地", "gnd")],
                ],
            },
            "wires": [
                {"side": "car", "pin": 8, "con2": 1, "color": "gnd", "top_bypass": True, "label": "公头 8脚(GND/印5) 直连 1脚 ↔ 板内直通 26脚"},
                {"side": "car", "pin": 4, "con2": 2, "color": "ign"},
                {"side": "car", "pin": 7, "con2": 4, "color": "can_h"},
                {"side": "car", "pin": 3, "con2": 6, "color": "can_l"},
                {"side": "car", "pin": 5, "con2": 12, "color": "p12v"},
                {"side": "mpc", "pin": 5, "con2": 14, "color": "p12v"},
                {"side": "mpc", "pin": 4, "con2": 16, "color": "ign"},
                {"side": "mpc", "pin": 7, "con2": 22, "color": "can_h"},
                {"side": "mpc", "pin": 3, "con2": 24, "color": "can_l"},
                {"side": "mpc", "pin": 8, "con2": 26, "color": "gnd"},
            ],
            "term_3_5": {
                "shorted": False,
                "title": "3/5 脚留空（默认）",
                "lines": [
                    "Konik BYD-4 默认 3/5 留空",
                    "实测车身侧 3↔7 阻值复核：",
                    "• ≈60Ω → 保持 3/5 留空",
                    "• ≈120Ω → 改为短接 3↔5",
                ],
            },
            "term_23_25": {
                "shorted": True,
                "title": "23–25 脚短接（默认）",
                "lines": [
                    "与 Konik BYD-4 一致（R7//R8=60Ω）",
                    "实测摄像头侧 3↔7 阻值终判：",
                    "• 无穷大(∞) → 保持 23↔25 短接",
                    "• ≈120Ω → 改为断开 23/25",
                ],
            },
            "mid_box": {
                "title": "Konik BYD-4 核实 · TE 反序印字 & KL15 双方案",
                "border": "#d97706",
                "bg": "#fffbeb",
                "title_color": "#b45309",
                "lines": [
                    "★ 车身侧 TE 1565804-2 反序印字（勿按母壳号盲数）：",
                    "  母8(GND)↔印5 · 母4(IGN)↔印1 · 母7(H)↔印6 · 母3(L)↔印2",
                    "• KL15(5脚/印8)双方案：方案一过 12/14(如图)；",
                    "  方案二按 BYD-4 单线直通 PT1 绕过黑熊 12/14",
                    "• Wakeup(4脚/印1→2/16)：必测上电12V、熄火0V",
                    "★ 公母已按金属端子统一（公=车身侧 / 母=摄像头侧）",
                    "• 1/2/6 脚预留空孔；BYD-4 156804-2 实为 1565804-2",
                ],
            },
            "legend_extra": "红实线为方案一 KL15 过 12/14；方案二按 Konik BYD-4 用单线直通 PT1 绕过黑熊",
            "table_rows": [
                ("1 脚", "POWER_GND", "公头 8 脚（TE印5）", "1 对 1 直压；板内 1↔26 直通"),
                ("2 脚", "IGN", "公头 4 脚（TE印1）", "必测上电 12V 可触发 SBU2，熄火 0V"),
                ("3 / 5 脚", "CAN0 电阻", "默认留空（待测）", "BYD-4 留空；车身 120Ω 则改短接"),
                ("4 脚", "CAN0_H", "公头 7 脚（TE印6）", "必须断开（不可通母头 7 脚）"),
                ("6 脚", "CAN0_L", "公头 3 脚（TE印2）", "必须断开（不可通母头 3 脚）"),
                ("8 / 10 脚", "CAN1_H / L", "预留（留空）", "原图 2/6 脚标预留，BYD-4 留空"),
                ("12 脚", "POWER_+12V", "方案一公5（TE印8）", "方案二按 BYD-4 改 PT1 单线直通绕过"),
                ("14 脚", "POWER_+12V", "方案一母5（KL15）", "方案一板内 12↔14 并联；方案二留空"),
                ("16 脚", "IGN", "母头 4 脚（Wakeup）", "经板内 2↔16 传至摄像头"),
                ("18 / 20 脚", "CAN1_H / L", "预留（留空）", "原图 2/6 脚标预留"),
                ("22 脚", "CAN2_H", "母头 7 脚（CAN0_H）", "必须断开（不可通公头 7 脚）"),
                ("24 脚", "CAN2_L", "母头 3 脚（CAN0_L）", "必须断开（不可通公头 3 脚）"),
                ("26 脚", "POWER_GND", "母头 8 脚（GND）", "1 对 1 直压；经 1↔26 给摄像头共地"),
                ("23 / 25 脚", "CAN2 电阻", "默认短接（BYD-4）", "R7//R8=60Ω；镜头实测 120Ω 则断开"),
            ],
            "md_checks": {
                1: "8", 2: "4", 4: "7", 6: "3", 12: "5",
                14: "5", 16: "4", 22: "7", 24: "3", 26: "8",
            },
            "multimeter_steps": [
                ("① 绝缘防短", "未插黑熊/未插车时，测 12/14(KL15)、2/16(Wakeup) 对 1/26(GND) 阻值 → 必须无穷大（不蜂鸣）。"),
                ("② 底盘断开", "公头 7↔母头 7、公头 3↔母头 3 必须完全不导通；公头 7/3 唯一通 4/6，母头 7/3 唯一通 22/24。"),
                ("③ 电压与阻值", "必测 Wakeup 上电稳定 12V 且熄火 0V；确认 23↔25 短接(0Ω)、3↔5 断开并实测 3↔7 阻值终判；插黑熊(断电)复测直通；上电插主机前测 CON1 4脚=5V、5脚=12V。"),
            ],
            "safety_banner": [
                "1. 【TE 反序印字】车身侧 TE 1565804-2 模压号与摄像头侧 TE 1376352-1 反序（8↔5/4↔1/7↔6/3↔2/5↔8），压线必先对插核孔！",
                "2. 【终端电阻】已按 Konik BYD-4 设为默认 23↔25 短接，上车前仍须实测车身与镜头 3↔7 阻值终判！",
                "3. 【供电安全】方案一 KL15 接 12/14 后 CON1 5脚带 12V，不用务必退针绝缘；方案二可按 BYD-4 改 PT1 单线直通隔离原车 KL15。",
                "4. 【防反与口径】26 针 CON2 以胶壳 1 号脚三角标为准；公母已按金属端子统一（公=车身侧 / 母=摄像头侧）。",
            ],
        },
        # 4. 2021 秦 PLUS DM-i (12-pin 2x6, TE 1318774-1)
        {
            "id": "qin_plus_dmi_12pin",
            "title": "秦 PLUS DM-i 12 针 ↔ 黑熊 26 针 CON2 & 5pin CON1 接线图",
            "badges": ["B类·白壳TE 12针 (BYD-5)", "已验证基线 · 0焊点直压 · 背面镜像已核"],
            "source_note": "依据：2021款秦PLUS原厂图 + Konik BYD-5 (TE 1318774-1 / 1565894-1) & 黑熊原理图",
            "md_file": "plus_dm_i_openpilot.md",
            "png_file": "秦PLUS_DMi_黑熊完整接线图_最终版.png",
            "car_conn": {
                "title": "公头背面（TE 1565894-1 · 插原车 P13 线束 / 车身侧）",
                "subtitle": "背面出线视角（1-6排朝上，卡扣朝上；左→右 1..6 / 7..12）",
                "latch_label": "▲ 卡扣朝上",
                "rows": 2,
                "cols": 6,
                "layout": [
                    [(1, "空", "empty"), (2, "空", "empty"), (3, "空", "empty"),
                     (4, "空", "empty"), (5, "底盘H", "can_h"), (6, "雷达H", "can1_h")],
                    [(7, "IG1/IGN", "ign"), (8, "空", "empty"), (9, "空", "empty"),
                     (10, "GND", "gnd"), (11, "底盘L", "can_l"), (12, "雷达L", "can1_l")],
                ],
                "mate_pairs": [(5, 5), (6, 6), (7, 7), (10, 10), (11, 11), (12, 12)],
            },
            "mpc_conn": {
                "title": "母头背面（TE 1318774-1 · 插原车 MPC 摄像头）",
                "subtitle": "背面出线视角（1-6排朝上，卡扣朝上；左→右 6..1 / 12..7，与公头镜像）",
                "latch_label": "▲ 卡扣朝上",
                "rows": 2,
                "cols": 6,
                "layout": [
                    [(6, "雷达H", "can1_h"), (5, "底盘H", "can_h"), (4, "空", "empty"),
                     (3, "空", "empty"), (2, "空", "empty"), (1, "空", "empty")],
                    [(12, "雷达L", "can1_l"), (11, "底盘L", "can_l"), (10, "GND", "gnd"),
                     (9, "空", "empty"), (8, "空", "empty"), (7, "IG1/IGN", "ign")],
                ],
            },
            "wires": [
                {"side": "car", "pin": 10, "con2": 1, "color": "gnd", "top_bypass": True, "label": "公头 10脚(GND) 直连 1脚 ↔ 板内直通 26脚"},
                {"side": "car", "pin": 7, "con2": 2, "color": "ign"},
                {"side": "car", "pin": 5, "con2": 4, "color": "can_h"},
                {"side": "car", "pin": 11, "con2": 6, "color": "can_l"},
                {"side": "car", "pin": 6, "con2": 8, "color": "can1_h"},
                {"side": "car", "pin": 12, "con2": 10, "color": "can1_l"},
                {"side": "mpc", "pin": 7, "con2": 16, "color": "ign"},
                {"side": "mpc", "pin": 6, "con2": 18, "color": "can1_h"},
                {"side": "mpc", "pin": 12, "con2": 20, "color": "can1_l"},
                {"side": "mpc", "pin": 5, "con2": 22, "color": "can_h"},
                {"side": "mpc", "pin": 11, "con2": 24, "color": "can_l"},
                {"side": "mpc", "pin": 10, "con2": 26, "color": "gnd"},
            ],
            "term_3_5": {
                "shorted": False,
                "title": "3/5 脚保持留空",
                "lines": [
                    "秦 PLUS 车身侧底盘网自带 60Ω",
                    "短接会并入 R1_1 (120Ω)",
                    "将总线阻值拉低至 40Ω 引发报错",
                    "※ 切勿短接 3/5 脚",
                ],
            },
            "term_23_25": {
                "shorted": True,
                "title": "23–25 脚短接（默认）",
                "lines": [
                    "板载 R7 (120Ω) 常驻接 CAN2",
                    "短接并联 R8 (120Ω) = 60Ω",
                    "※ 若实测摄像头自带 120Ω 则断开",
                    "   （仅留 R7 与摄像头内阻并联成 60Ω）",
                ],
            },
            "mid_box": {
                "title": "+12V 常电（可选接线 · 供主机时必接）",
                "border": "#dc2626",
                "bg": "#fef2f2",
                "title_color": "#b91c1c",
                "lines": [
                    "• 方案 A（仅用黑熊）：",
                    "  12/14 脚留空，IGN 经 CR1 自动给黑熊供电",
                    "• 方案 B（黑熊带主机）：",
                    "  接顶棚 P15 2脚蓝/红(L/R) 常电 (IF11 7.5A)",
                    "  或 OBD 16脚常电 (IF04 10A)",
                    "★ 注意区分 P15 1脚红/蓝 IG1 与 2脚蓝/红常电！",
                    "• 12 脚与 14 脚板内并联，接其一即可",
                    "★ 公母按金属端子命名，核对时认准车身侧/MPC 侧",
                ],
            },
            "legend_extra": "原车 P13 底盘网(5/11)与雷达网(6/12)均为粉红+紫双绞线，严禁按颜色盲接",
            "table_rows": [
                ("1 脚", "POWER_GND", "公头 10 脚（黑 B）", "1 对 1 直压；与 26 脚板内铺铜直通（0 焊点）"),
                ("2 脚", "IGN", "公头 7 脚（红黄 R/Y）", "1 对 1 直压；经 CR1 自动给黑熊供电，与 16 脚直通"),
                ("3 / 5 脚", "CAN0 电阻", "留空", "车身侧底盘网自带 60Ω，切勿短接"),
                ("4 脚", "CAN0_H", "公头 5 脚（粉红 P）", "必须断开（不可通母头 5 脚）"),
                ("6 脚", "CAN0_L", "公头 11 脚（紫 V）", "必须断开（不可通母头 11 脚）"),
                ("8 / 10 脚", "CAN1_H / L", "公头 6 / 12 脚（粉/紫）", "雷达子网（板内 8↔18、10↔20 直通供 CAN1 监听）"),
                ("12 / 14 脚", "POWER_+12V", "可选 / 不接 12 针", "仅用黑熊留空；带主机接 P15 2脚蓝/红(IF11)或 OBD 16脚"),
                ("16 脚", "IGN", "母头 7 脚（摄像头）", "1 对 1 直压；经板内 2↔16 给摄像头供 IG1 电"),
                ("18 / 20 脚", "CAN1_H / L", "母头 6 / 12 脚（摄像头）", "与 8/10 组成串接监听；纯横向不读雷达可四脚留空"),
                ("22 脚", "CAN2_H", "母头 5 脚（摄像头）", "必须断开（不可通公头 5 脚）"),
                ("24 脚", "CAN2_L", "母头 11 脚（摄像头）", "必须断开（不可通公头 11 脚）"),
                ("26 脚", "POWER_GND", "母头 10 脚（摄像头）", "1 对 1 直压；经板内 1↔26 给摄像头提供共地"),
                ("23 / 25 脚", "CAN2 电阻", "两脚短接", "并联板载 R7+R8（120Ω×2 = 60Ω）；镜头自带 120Ω 则断开"),
                ("7~21 奇", "板内直通", "全部留空", "7-21 / 9-19 / 11-17 / 13-15 备用直通通道"),
            ],
            "md_checks": {
                1: "10", 2: "7", 4: "5", 6: "11", 8: "6", 10: "12",
                16: "7", 18: "6", 20: "12", 22: "5", 24: "11", 26: "10",
            },
            "multimeter_steps": [
                ("① 绝缘防短", "未插黑熊/未插车时，测 12/14(+12V)、2/16(IGN) 对 1/26(GND) 阻值 → 必须无穷大（不蜂鸣）。"),
                ("② 底盘断开", "公头 5↔母头 5、公头 11↔母头 11 必须完全不导通；公头 5/11 唯一通 4/6，母头 5/11 唯一通 22/24。"),
                ("③ 逐脚与上电", "未插黑熊测 1 对 1 唯一导通（公 10/7/6/12↔1/2/8/10，母 7/6/12/10↔16/18/20/26），23↔25 导通(0Ω)、3↔5 断开；插黑熊(断电)复测 6 路直通；上电插主机前实测 CON1 4脚=5V、5脚=12V。"),
            ],
            "safety_banner": [
                "1. 原车 P13 底盘网(5/11)与雷达网(6/12)均为“粉红+紫”线，严禁按颜色盲接，务必按胶壳本体压印脚号核对！",
                "2. 公母按金属端子命名（公=车身侧 TE 1565894-1，印字与母头 1318774-1 反序：10↔9/7↔12/5↔2/11↔8），压线必对插核孔并核对背面镜像。",
                "3. 26 针 CON2 压线以胶壳本体 1 号脚三角标为准，防奇偶排压反！",
                "4. 用黑熊给主机供电须接 P15 2脚蓝/红常电(IF11 7.5A)或 OBD 16脚(IF04 10A)，严禁让主机大电流走 P13 7脚(UF39 仅 5A)！",
            ],
        },
        # 5. 元 PLUS / ATTO 3 (8-pin 2x4, Konik BYD-2 + comma.ai Template_Harness BYD ATTO3)
        {
            "id": "yuan_plus_atto3_8pin",
            "title": "元 PLUS / ATTO 3 8 针 ↔ 黑熊 26 针 CON2 & 5pin CON1 接线图",
            "badges": ["A类·黑壳8针 (BYD-2) · 严禁与汉8针混用", "实验版 · 双源核实 · 默认 3↔5"],
            "source_note": "依据：comma.ai BYD ATTO3 官方模板 + Konik BYD-2 (A0255458826 / 0495450828) & 黑熊原理图",
            "md_file": "yuan_plus_atto3_8pin_openpilot.md",
            "png_file": "元PLUS_ATTO3_8针_黑熊完整接线图_实验版.png",
            "car_conn": {
                "title": "CAR 端 8 针公头（Merc. 0495450828 · 车身侧）",
                "subtitle": "TE 1-1355211-2 · 统一背面出线视角（卡扣朝上，左→右 1..4 / 5..8）",
                "latch_label": "▲ 卡扣朝上",
                "rows": 2,
                "cols": 4,
                "layout": [
                    [(1, "GND", "gnd"), (2, "IG1/IGN", "ign"), (3, "私CAN_H", "can1_h"), (4, "底盘CAN_H", "can_h")],
                    [(5, "空", "empty"), (6, "空", "empty"), (7, "私CAN_L", "can1_l"), (8, "底盘CAN_L", "can_l")],
                ],
                "mate_pairs": [(1, 1), (2, 2), (3, 3), (4, 4), (7, 7), (8, 8)],
            },
            "mpc_conn": {
                "title": "MPC 端 8 针母头（Merc. A0255458826 · 摄像头侧）",
                "subtitle": "TE 1-1670459-2 · 统一背面出线视角（卡扣朝上，与 CAR 水平镜像）",
                "latch_label": "▲ 卡扣朝上",
                "rows": 2,
                "cols": 4,
                "layout": [
                    [(4, "底盘CAN_H", "can_h"), (3, "私CAN_H", "can1_h"), (2, "IG1/IGN", "ign"), (1, "GND", "gnd")],
                    [(8, "底盘CAN_L", "can_l"), (7, "私CAN_L", "can1_l"), (6, "空", "empty"), (5, "空", "empty")],
                ],
            },
            "wires": [
                {"side": "car", "pin": 1, "con2": 1, "color": "gnd", "top_bypass": True, "label": "CAR 1脚(GND) 直连 1脚 ↔ 板内直通 26脚"},
                {"side": "car", "pin": 2, "con2": 2, "color": "ign"},
                {"side": "car", "pin": 4, "con2": 4, "color": "can_h"},
                {"side": "car", "pin": 8, "con2": 6, "color": "can_l"},
                {"side": "car", "pin": 3, "con2": 8, "color": "can1_h", "dashed": True},
                {"side": "car", "pin": 7, "con2": 10, "color": "can1_l", "dashed": True},
                {"side": "mpc", "pin": 2, "con2": 16, "color": "ign"},
                {"side": "mpc", "pin": 3, "con2": 18, "color": "can1_h", "dashed": True},
                {"side": "mpc", "pin": 7, "con2": 20, "color": "can1_l", "dashed": True},
                {"side": "mpc", "pin": 4, "con2": 22, "color": "can_h"},
                {"side": "mpc", "pin": 8, "con2": 24, "color": "can_l"},
                {"side": "mpc", "pin": 1, "con2": 26, "color": "gnd"},
            ],
            "term_3_5": {
                "shorted": True,
                "title": "3–5 脚短接（默认）",
                "lines": [
                    "Konik BYD-2 默认短接 3↔5 脚",
                    "并入 R1_1 (120Ω) 供车身侧 CAN0",
                    "※ 若实测车身 4↔8 ≈60Ω 且镜头∞",
                    "   则改为断开 3/5、短接 23/25",
                ],
            },
            "term_23_25": {
                "shorted": False,
                "title": "23/25 脚留空（默认）",
                "lines": [
                    "Konik BYD-2 默认未短 23/25",
                    "K1 吸合后板载 R7 (120Ω) 常驻",
                    "※ 实测镜头 4↔8 无内阻(∞)时短接",
                    "   R7 // R8 = 60Ω",
                ],
            },
            "mid_box": {
                "title": "私有 CAN(3/7) 双方案 & 防混用警示",
                "border": "#dc2626",
                "bg": "#fef2f2",
                "title_color": "#b91c1c",
                "lines": [
                    "★ 严禁与 20-21 款汉 8 针混用（同胶壳不同线序）：",
                    "  元PLUS 底盘=4/8、点火=2、私CAN=3/7（仅1脚GND相同）",
                    "• 方案一（0焊点监听版 · 如图虚线）：",
                    "  CAR 3/7 → 8/10，MPC 3/7 → 18/20，板内直通监听",
                    "• 方案二（Konik BYD-2 直通版）：",
                    "  线束直连 CAR 3↔MPC 3、7↔7，8/10/18/20 留空",
                    "• 端子与汉通用：母 TE 2298132-1 / 公 TE 1-928918-1",
                    "• +12V(12/14)：方案 A 留空；带主机另接常电",
                ],
            },
            "legend_extra": "虚线蓝/灰为方案一(板内直通监听)；方案二按 Konik BYD-2 直接将 3↔3、7↔7 点对点直连",
            "table_rows": [
                ("1 脚", "POWER_GND", "CAR 1 脚（GND）", "1 对 1 直压；板内 1↔26 直通"),
                ("2 脚", "IGN", "CAR 2 脚（IG1）", "1 对 1 直压；经 CR1 供电，板内 2↔16"),
                ("3 / 5 脚", "CAN0 电阻", "默认短接", "BYD-2 短接 3↔5；车身 60Ω 则断开"),
                ("4 脚", "CAN0_H", "CAR 4 脚（底盘H）", "必须断开（不可通 MPC 4 脚）"),
                ("6 脚", "CAN0_L", "CAR 8 脚（底盘L）", "必须断开（不可通 MPC 8 脚）"),
                ("8 / 10 脚", "CAN1_H / L", "方案一 CAR 3/7", "方案二按 BYD-2 改 3↔3/7↔7 线束直通"),
                ("12 / 14 脚", "POWER_+12V", "可选 / 留空", "仅黑熊留空；带主机另接常电（待查保险丝）"),
                ("16 脚", "IGN", "MPC 2 脚（IG1）", "1 对 1 直压；经 2↔16 给摄像头供 IG1"),
                ("18 / 20 脚", "CAN1_H / L", "方案一 MPC 3/7", "方案一板内直通监听；方案二留空"),
                ("22 脚", "CAN2_H", "MPC 4 脚（底盘H）", "必须断开（不可通 CAR 4 脚）"),
                ("24 脚", "CAN2_L", "MPC 8 脚（底盘L）", "必须断开（不可通 CAR 8 脚）"),
                ("26 脚", "POWER_GND", "MPC 1 脚（GND）", "1 对 1 直压；经 1↔26 给摄像头共地"),
                ("23 / 25 脚", "CAN2 电阻", "默认留空", "若实测镜头 4↔8 ∞ 且车身 60Ω 则短接"),
                ("7~21 奇", "板内直通", "全部留空", "7-21 / 9-19 / 11-17 / 13-15 备用"),
            ],
            "md_checks": {
                1: "1", 2: "2", 4: "4", 6: "8", 8: "3", 10: "7",
                16: "2", 18: "3", 20: "7", 22: "4", 24: "8", 26: "1",
            },
            "multimeter_steps": [
                ("① 绝缘防短", "未插黑熊/未插车时，测 12/14(+12V)、2/16(IGN) 对 1/26(GND) 阻值 → 必须无穷大（不蜂鸣）。"),
                ("② 底盘断开", "CAR 4↔MPC 4、CAR 8↔MPC 8 必须完全不导通；CAR 4/8 唯一通 4/6，MPC 4/8 唯一通 22/24。"),
                ("③ 导通与阻值", "确认 3/7 私 CAN 直通（方案一插黑熊后通，方案二直接 0Ω）；测 3↔5 短接(0Ω)、23↔25 断开并实测 4↔8 阻值终判；上电插主机前测 CON1 4脚=5V、5脚=12V。"),
            ],
            "safety_banner": [
                "1. 【严禁混用】元 PLUS 与 20-21 汉同为 8 针奔驰/TE 胶壳但线序完全不同（元PLUS 底盘=4/8、点火=2、私CAN=3/7），严禁互插！",
                "2. 【私有 CAN】3/7 脚必须保持直通（方案一走黑熊 8/10↔18/20，方案二按 BYD-2 直接对连），切勿断开！",
                "3. 【终端电阻】默认按 Konik BYD-2 短接 3↔5，上车前必测车身与镜头 4↔8 阻值终判！",
                "4. 【防反与带电】26 针 CON2 以胶壳 1 号脚三角标为准；方案 A 上电后 CON1 5脚仍带 12V，不用务必退针或热缩绝缘！",
            ],
        },
    ]


def validate_specs(specs: List[dict]) -> None:
    """Strictly validate pinout integrity against Black Panda schematic truth."""
    for s in specs:
        sid = s["id"]
        car_pins = {p: (lbl, col) for row in s["car_conn"]["layout"] for p, lbl, col in row}
        mpc_pins = {p: (lbl, col) for row in s["mpc_conn"]["layout"] for p, lbl, col in row}

        # Check all cavity numbers are unique and cover 1..N
        n_car = s["car_conn"]["rows"] * s["car_conn"]["cols"]
        n_mpc = s["mpc_conn"]["rows"] * s["mpc_conn"]["cols"]
        assert len(car_pins) == n_car and set(car_pins) == set(range(1, n_car + 1)), f"{sid}: bad CAR grid"
        assert len(mpc_pins) == n_mpc and set(mpc_pins) == set(range(1, n_mpc + 1)), f"{sid}: bad MPC grid"

        # Check mating pairs share exact signal color (except empty)
        for cp, mp in s["car_conn"]["mate_pairs"]:
            assert car_pins[cp][1] == mpc_pins[mp][1], (
                f"{sid}: mate pair CAR {cp}({car_pins[cp]}) != MPC {mp}({mpc_pins[mp]})"
            )

        # Check CON2 uniqueness and exact official net compatibility
        used_con2 = set()
        used_car = set()
        used_mpc = set()
        can0_pins = {}
        can2_pins = {}
        for w in s["wires"]:
            c2 = w["con2"]
            assert c2 in CON2_OFFICIAL_NETS, f"{sid}: invalid CON2 pin {c2}"
            assert c2 not in used_con2, f"{sid}: duplicate CON2 pin {c2}"
            used_con2.add(c2)
            net = CON2_OFFICIAL_NETS[c2]
            if w["side"] == "car":
                assert w["pin"] not in used_car, f"{sid}: duplicate CAR pin {w['pin']}"
                used_car.add(w["pin"])
                sig_col = car_pins[w["pin"]][1]
                assert c2 in (1, 2, 4, 6, 8, 10, 12), f"{sid}: CAR pin wired to non-CAR CON2 {c2}"
            else:
                assert w["pin"] not in used_mpc, f"{sid}: duplicate MPC pin {w['pin']}"
                used_mpc.add(w["pin"])
                sig_col = mpc_pins[w["pin"]][1]
                assert c2 in (14, 16, 18, 20, 22, 24, 26), f"{sid}: MPC pin wired to non-MPC CON2 {c2}"

            # Validate semantic net match
            if net == "POWER_GND":
                assert sig_col == "gnd", f"{sid}: CON2 {c2} GND mismatch"
            elif net == "IGN":
                assert sig_col == "ign", f"{sid}: CON2 {c2} IGN mismatch"
            elif net == "POWER_+12V":
                assert sig_col == "p12v", f"{sid}: CON2 {c2} +12V mismatch"
            elif net == "CAN0_H":
                assert sig_col == "can_h"
                can0_pins["H"] = (w["side"], w["pin"])
            elif net == "CAN0_L":
                assert sig_col == "can_l"
                can0_pins["L"] = (w["side"], w["pin"])
            elif net == "CAN2_H":
                assert sig_col == "can_h"
                can2_pins["H"] = (w["side"], w["pin"])
            elif net == "CAN2_L":
                assert sig_col == "can_l"
                can2_pins["L"] = (w["side"], w["pin"])
            elif net == "CAN1_H":
                assert sig_col == "can1_h"
            elif net == "CAN1_L":
                assert sig_col == "can1_l"
            else:
                raise AssertionError(f"{sid}: unexpected wire on CON2 {c2} ({net})")

        # Strict mirror-symmetry check for Qin PLUS 12-pin (same physical pin numbers on both housings)
        if sid == "qin_plus_dmi_12pin":
            cols = s["car_conn"]["cols"]
            for r in range(s["car_conn"]["rows"]):
                for c in range(cols):
                    assert s["car_conn"]["layout"][r][c][0] == s["mpc_conn"]["layout"][r][cols - 1 - c][0], (
                        f"{sid}: rear-view mirror mismatch at row {r} col {c}"
                    )

        # Strict CAN0 / CAN2 separation
        assert set(can0_pins) == {"H", "L"} and set(can2_pins) == {"H", "L"}, f"{sid}: missing CAN0/CAN2"
        assert can0_pins["H"][0] == "car" and can2_pins["H"][0] == "mpc", f"{sid}: CAN0/CAN2 side error"
        assert not (s["term_3_5"]["shorted"] and s["term_23_25"]["shorted"]), (
            f"{sid}: cannot short both 3/5 and 23/25"
        )
        print(f"[VALIDATE OK] {sid}: {len(s['wires'])} wires, CAR {n_car}P, MPC {n_mpc}P, CAN0/CAN2 separated")


def verify_markdown_tables(specs: List[dict]) -> None:
    """Assert every CON2 pin->vehicle pin mapping inside each .md guide matches spec."""
    for s in specs:
        md_path = HARNESS_DIR / s["md_file"]
        assert md_path.exists(), f"Missing markdown guide: {md_path}"
        text = md_path.read_text(encoding="utf-8")
        assert s["png_file"] in text, f"{md_path.name}: missing image ref {s['png_file']}"

        # Parse ONLY the CON2 section table (stop before CON1 section)
        in_con2 = False
        parsed: Dict[int, str] = {}
        for line in text.splitlines():
            if "CON2` 逐孔接线对照表" in line:
                in_con2 = True
                continue
            if in_con2 and line.startswith("### 3."):
                break
            if not in_con2:
                continue
            # Match single pin "| **4 脚** |" or pair "| **8 / 10 脚** |"
            m = re.match(r"^\|\s*\*\*(\d+)(?:\s*/\s*(\d+))?\s*脚\*\*\s*\|[^|]+\|\s*([^|]+)\|", line)
            if m:
                c2_a = int(m.group(1))
                c2_b = int(m.group(2)) if m.group(2) else None
                cell = m.group(3)
                parsed[c2_a] = cell
                if c2_b is not None:
                    parsed[c2_b] = cell

        for c2, expected_vpin in s["md_checks"].items():
            assert c2 in parsed, f"{md_path.name}: CON2 pin {c2} row missing in markdown table"
            cell_clean = parsed[c2].replace("**", "").replace("`", "")
            # Must contain exact pin number followed by " 脚" or "脚" or "/<pin>"
            pattern = rf"(?<!\d){re.escape(expected_vpin)}(?!\d)"
            assert re.search(pattern, cell_clean), (
                f"{md_path.name}: CON2 {c2} expects vehicle pin {expected_vpin}, got cell: {parsed[c2]!r}"
            )
        print(f"[VERIFY-MD OK] {md_path.name}: {len(s['md_checks'])} CON2 mappings matched 100%")


def _con2_pin_xy(pin: int) -> Tuple[float, float]:
    """Return (x, y) anchor on the CON2 chip box (x=455..535)."""
    if pin % 2 == 0:
        row = (pin // 2) - 1
        return (455.0, 105.0 + row * 46.0)
    else:
        row = (pin - 1) // 2
        return (535.0, 105.0 + row * 46.0)


def _draw_connector(conn: dict, x0: float, y0: float, max_w: float, max_h: float, row_gap: float = 0.0, col_gap: float = 0.0) -> Tuple[str, Dict[int, Tuple[float, float, float, float]]]:
    """Render a connector grid box and return SVG markup + pin cell centers & edges."""
    rows = conn["rows"]
    cols = conn["cols"]
    pad = 8
    header_h = 22
    cw = (max_w - pad * 2 - col_gap * (cols - 1)) / cols
    ch = (max_h - header_h - pad * 2 - row_gap * (rows - 1)) / rows
    box_h = header_h + pad * 2 + ch * rows + row_gap * (rows - 1)

    parts = []
    # Title & subtitle above box
    parts.append(f'<text x="{x0}" y="{y0 - 22}" font-size="12.5" font-weight="700" fill="#0f172a">{html.escape(conn["title"])}</text>')
    parts.append(f'<text x="{x0}" y="{y0 - 7}" font-size="9.3" fill="#475569">{html.escape(conn["subtitle"])}</text>')

    # Outer housing shell
    parts.append(
        f'<rect x="{x0}" y="{y0}" width="{max_w}" height="{box_h}" rx="7" '
        f'fill="#f8fafc" stroke="#475569" stroke-width="1.8"/>'
    )
    # Latch bar at top
    lw = min(130, max_w * 0.44)
    lx = x0 + (max_w - lw) / 2
    parts.append(
        f'<rect x="{lx}" y="{y0 + 3}" width="{lw}" height="15" rx="3" fill="#334155"/>'
        f'<text x="{x0 + max_w/2}" y="{y0 + 14}" font-size="9" font-weight="700" '
        f'fill="#ffffff" text-anchor="middle">{html.escape(conn["latch_label"])}</text>'
    )

    anchors: Dict[int, Tuple[float, float, float, float]] = {}
    for r in range(rows):
        for c in range(cols):
            pin_num, label, col_key = conn["layout"][r][c]
            cx = x0 + pad + c * (cw + col_gap)
            cy = y0 + header_h + pad + r * (ch + row_gap)
            stroke_c = COLORS.get(col_key, "#94a3b8")
            fill_c = COLOR_BG.get(col_key, "#f8fafc")
            sw = 1.6 if col_key != "empty" else 0.9
            dash = ' stroke-dasharray="3,2"' if col_key == "empty" else ""
            parts.append(
                f'<rect x="{cx + 1.5}" y="{cy + 1.5}" width="{cw - 3}" height="{ch - 3}" rx="3.5" '
                f'fill="{fill_c}" stroke="{stroke_c}" stroke-width="{sw}"{dash}/>'
            )
            num_fs = 10.5 if cols <= 4 else 9.5
            lbl_fs = 9.0 if cols <= 4 else 7.2
            txt_col = "#0f172a" if col_key != "empty" else "#94a3b8"
            parts.append(
                f'<text x="{cx + cw/2}" y="{cy + ch*0.42}" font-size="{num_fs}" font-weight="800" '
                f'fill="{txt_col}" text-anchor="middle">{pin_num}</text>'
            )
            parts.append(
                f'<text x="{cx + cw/2}" y="{cy + ch*0.76}" font-size="{lbl_fs}" font-weight="600" '
                f'fill="{stroke_c if col_key != "empty" else "#94a3b8"}" text-anchor="middle">{html.escape(label)}</text>'
            )
            anchors[pin_num] = (cx + cw / 2, cy + ch / 2, cx + cw - 1.5, cy + ch - 1.5)
    return "\n".join(parts), anchors


def build_svg(spec: dict) -> str:
    svg_w, svg_h = 870, 770
    parts: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{svg_w}" height="{svg_h}" viewBox="0 0 {svg_w} {svg_h}" '
        f'style="font-family: -apple-system, BlinkMacSystemFont, \'PingFang SC\', \'Hiragino Sans GB\', \'Microsoft YaHei\', sans-serif; background:#ffffff;">'
    ]

    # Connector geometry with crisp gaps for clean wire exits (zero overlap with text!)
    is_vert = spec["car_conn"]["rows"] == 4
    if is_vert:
        car_x, car_y, car_w, car_h = 22, 66, 256, 184
        mpc_x, mpc_y, mpc_w, mpc_h = 22, 502, 256, 190
        rgap, cgap = 8.0, 0.0
    else:
        car_x, car_y, car_w, car_h = 14, 66, 294, 152
        mpc_x, mpc_y, mpc_w, mpc_h = 14, 536, 294, 152
        rgap, cgap = 20.0, 0.0

    car_svg, car_anc = _draw_connector(spec["car_conn"], car_x, car_y, car_w, car_h, row_gap=rgap, col_gap=cgap)
    mpc_svg, mpc_anc = _draw_connector(spec["mpc_conn"], mpc_x, mpc_y, mpc_w, mpc_h, row_gap=rgap, col_gap=cgap)
    parts.append(car_svg)
    parts.append(mpc_svg)

    # Middle info box between CAR and MPC
    mb = spec["mid_box"]
    mb_y = car_y + car_h + (22 if is_vert else 28)
    mb_h = mpc_y - mb_y - (42 if is_vert else 44)
    mb_w = 294 if not is_vert else 276
    mb_x = 14
    parts.append(
        f'<rect x="{mb_x}" y="{mb_y}" width="{mb_w}" height="{mb_h}" rx="7" '
        f'fill="{mb["bg"]}" stroke="{mb["border"]}" stroke-width="1.5"/>'
    )
    parts.append(
        f'<text x="{mb_x + 10}" y="{mb_y + 19}" font-size="11" font-weight="800" '
        f'fill="{mb["title_color"]}">{html.escape(mb["title"])}</text>'
    )
    parts.append(f'<line x1="{mb_x + 10}" y1="{mb_y + 26}" x2="{mb_x + mb_w - 10}" y2="{mb_y + 26}" stroke="{mb["border"]}" stroke-width="0.7" opacity="0.45"/>')
    line_gap = min(20.0, (mb_h - 36) / max(1, len(mb["lines"])))
    for i, line in enumerate(mb["lines"]):
        ly = mb_y + 43 + i * line_gap
        is_warn = line.startswith(("★", "!"))
        parts.append(
            f'<text x="{mb_x + 9}" y="{ly}" font-size="9.2" font-weight="{"700" if is_warn else "500"}" '
            f'fill="{"#991b1b" if is_warn else "#1e293b"}">{html.escape(line)}</text>'
        )

    # Black Panda CON2 box (x=455..535, 13 rows y=82..680)
    parts.append('<text x="495" y="48" font-size="13" font-weight="800" fill="#0f172a" text-anchor="middle">黑熊主板 CON2（26针逻辑脚位图）</text>')
    parts.append('<text x="495" y="62" font-size="8.6" font-weight="700" fill="#b91c1c" text-anchor="middle">Molex 501646-2600 · 非背面实体图！以 1 号脚三角标为准</text>')
    parts.append('<text x="475" y="76" font-size="8.5" font-weight="700" fill="#475569" text-anchor="middle">偶数排</text>')
    parts.append('<text x="515" y="76" font-size="8.5" font-weight="700" fill="#475569" text-anchor="middle">奇数排</text>')
    parts.append('<rect x="455" y="82" width="80" height="598" rx="4" fill="#ffffff" stroke="#1e293b" stroke-width="2"/>')
    parts.append('<line x1="495" y1="82" x2="495" y2="680" stroke="#94a3b8" stroke-width="1"/>')

    # Map pin net short label for right side of CON2
    con2_short = {
        1: ("POWER_GND (↔26)", "#1e293b"),
        3: ("CAN0_H (电阻端)", "#64748b"),
        5: ("R1_1 120Ω (电阻端)", "#64748b"),
        7: ("7-21 板内直通(空)", "#94a3b8"),
        9: ("9-19 板内直通(空)", "#94a3b8"),
        11: ("11-17 板内直通(空)", "#94a3b8"),
        13: ("13-15 板内直通(空)", "#94a3b8"),
        15: ("15-13 板内直通(空)", "#94a3b8"),
        17: ("17-11 板内直通(空)", "#94a3b8"),
        19: ("19-9 板内直通(空)", "#94a3b8"),
        21: ("21-7 板内直通(空)", "#94a3b8"),
        23: ("CAN2_L (常驻R7)", "#64748b"),
        25: ("R8 120Ω (电阻端)", "#64748b"),
    }
    con2_even_label = {
        2: ("IGN", "ign"),
        4: ("CAN0_H", "can_h"),
        6: ("CAN0_L", "can_l"),
        8: ("CAN1_H", "can1_h"),
        10: ("CAN1_L", "can1_l"),
        12: ("+12V", "p12v"),
        14: ("+12V", "p12v"),
        16: ("IGN", "ign"),
        18: ("CAN1_H", "can1_h"),
        20: ("CAN1_L", "can1_l"),
        22: ("CAN2_H", "can_h"),
        24: ("CAN2_L", "can_l"),
        26: ("GND", "gnd"),
    }

    for i in range(13):
        ry = 82 + i * 46
        yc = ry + 23
        even_p = (i + 1) * 2
        odd_p = i * 2 + 1
        if i > 0:
            parts.append(f'<line x1="455" y1="{ry}" x2="535" y2="{ry}" stroke="#cbd5e1" stroke-width="0.9"/>')
        e_lbl, e_col = con2_even_label[even_p]
        is_used_even = any(w["con2"] == even_p for w in spec["wires"])
        if is_used_even:
            parts.append(f'<rect x="456" y="{ry+1}" width="38" height="44" fill="{COLOR_BG[e_col]}" opacity="0.8"/>')
        parts.append(f'<text x="475" y="{yc + 4}" font-size="13" font-weight="800" fill="{"#0f172a" if is_used_even else "#94a3b8"}" text-anchor="middle">{even_p}</text>')
        parts.append(f'<text x="515" y="{yc + 4}" font-size="13" font-weight="800" fill="{"#0f172a" if odd_p in (1,3,5,23,25) else "#94a3b8"}" text-anchor="middle">{odd_p}</text>')

        if is_used_even or even_p in (12, 14):
            parts.append(
                f'<text x="450" y="{yc - 6}" font-size="8.2" font-weight="700" '
                f'fill="{COLORS[e_col]}" text-anchor="end">{html.escape(e_lbl)}</text>'
            )

        olbl, ocol = con2_short[odd_p]
        if odd_p == 1:
            # Place above horizontal wire y=105 so bypass line never crosses text
            parts.append(
                f'<text x="541" y="{yc - 7}" font-size="8.0" font-weight="700" fill="{ocol}">POWER_GND</text>'
                f'<text x="541" y="{yc + 12}" font-size="7.4" fill="#64748b">(板内↔26)</text>'
            )
        elif odd_p in (3, 5, 23, 25):
            # Place ABOVE horizontal jumper wire line so orange loop never strikes through text
            lbl = "CAN0_H" if odd_p == 3 else ("R1_1 120Ω" if odd_p == 5 else ("CAN2_L" if odd_p == 23 else "R8 120Ω"))
            parts.append(
                f'<text x="543" y="{yc - 6}" font-size="8.3" font-weight="700" fill="#334155">{lbl}</text>'
            )
        else:
            parts.append(
                f'<text x="543" y="{yc + 3}" font-size="8.3" font-weight="500" fill="{ocol}">{html.escape(olbl)}</text>'
            )

    # Wire routing (clean dedicated vertical lanes & generous row gaps, ZERO overlap!)
    car_wires = [w for w in spec["wires"] if w["side"] == "car" and not w.get("top_bypass")]
    mpc_wires = [w for w in spec["wires"] if w["side"] == "mpc" and not w.get("top_bypass")]
    bypass_wires = [w for w in spec["wires"] if w.get("top_bypass")]

    car_lanes = [408 - 14 * idx for idx in range(len(car_wires))]
    mpc_lanes = [408 - 14 * idx for idx in range(len(mpc_wires))]

    # Helper: row-gap Y center between row 0 and row 1 of horizontal 2x4 / 2x8 connector
    car_row_ch = (car_h - 38 - rgap) / 2
    car_gap_top = car_y + 30 + car_row_ch
    mpc_row_ch = (mpc_h - 38 - rgap) / 2
    mpc_gap_top = mpc_y + 30 + mpc_row_ch

    # Top GND bypass wire: route cleanly at y=18 (well ABOVE title y=44!), drop at x=604 into CON2 pin 1
    for w in bypass_wires:
        cx, cy, rx, _ = car_anc[w["pin"]]
        tx, ty = _con2_pin_xy(w["con2"])
        col = COLORS[w["color"]]
        if is_vert:
            bot_y = car_y + car_h + 7
            parts.append(
                f'<path d="M {cx:.1f},{cy + 16:.1f} L {cx:.1f},{bot_y:.1f} L 8,{bot_y:.1f} '
                f'L 8,18 L 604,18 L 604,{ty:.1f} L {tx:.1f},{ty:.1f}" '
                f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"/>'
            )
        elif spec["id"] in ("han_20_21_8pin", "yuan_plus_atto3_8pin"):
            parts.append(
                f'<path d="M {cx - 28:.1f},{cy:.1f} L 7,{cy:.1f} L 7,18 L 604,18 L 604,{ty:.1f} L {tx:.1f},{ty:.1f}" '
                f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"/>'
            )
        elif spec["id"] == "qin_plus_dmi_12pin":
            # CAR pin 10 (bottom row col 4) -> exit UP into row gap, LEFT around housing, up to y=18, across to CON2 pin 1
            gy_gnd = car_gap_top + 4.0
            parts.append(
                f'<path d="M {cx:.1f},{cy - 21:.1f} L {cx:.1f},{gy_gnd:.1f} L 7,{gy_gnd:.1f} '
                f'L 7,18 L 604,18 L 604,{ty:.1f} L {tx:.1f},{ty:.1f}" '
                f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"/>'
            )
        else:
            # Tang CAR pin 5 (top row) -> exit DOWN into row gap, right past housing, up to y=18, across to CON2 pin 1
            gy_gnd = car_gap_top + 2.2
            parts.append(
                f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{gy_gnd:.1f} L 318,{gy_gnd:.1f} '
                f'L 318,18 L 604,18 L 604,{ty:.1f} L {tx:.1f},{ty:.1f}" '
                f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"/>'
            )
        parts.append(f'<circle cx="{tx:.1f}" cy="{ty:.1f}" r="3" fill="{col}"/>')
        if w.get("label"):
            parts.append(
                f'<text x="456" y="13" font-size="8.7" font-weight="700" fill="{col}" text-anchor="middle">'
                f'{html.escape(w["label"])}</text>'
            )

    # CAR wires
    for idx, w in enumerate(car_wires):
        cx, cy, rx, _ = car_anc[w["pin"]]
        tx, ty = _con2_pin_xy(w["con2"])
        lx = car_lanes[idx]
        col = COLORS[w["color"]]
        dash = ' stroke-dasharray="5,3"' if w.get("dashed") else ""
        if spec["id"] in ("han_20_21_8pin", "yuan_plus_atto3_8pin"):
            if w["pin"] in (2, 3, 4):
                top_slot = {4: 0, 3: 1, 2: 2}[w["pin"]]
                gy = car_gap_top + 4.5 + top_slot * 5.2
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            else:
                # bottom row pins 7, 8 exit DOWN below CAR box
                bot_slot = {8: 0, 7: 1}[w["pin"]]
                by = car_y + car_h + 7 + bot_slot * 6.5
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{by:.1f} '
                    f'L {lx:.1f},{by:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
        elif spec["id"] == "qin_plus_dmi_12pin":
            if w["pin"] in (5, 6):
                gy = car_gap_top + (9.5 if w["pin"] == 5 else 15.5)
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            else:
                # bottom row pins 7 (col 1), 11 (col 5), 12 (col 6) exit BELOW CAR box
                by_slot = {7: 6.0, 11: 12.0, 12: 18.0}
                by = car_y + car_h + by_slot[w["pin"]]
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{by:.1f} '
                    f'L {lx:.1f},{by:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
        elif spec["id"] == "tang_songpro_16pin":
            if w["pin"] in (1, 2, 3):
                gy = car_gap_top + 6.8 + idx * 4.8
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            else:
                by = car_y + car_h + 7 + (idx - 3) * 6.5
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{by:.1f} '
                    f'L {lx:.1f},{by:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
        else:
            # Song PLUS vertical 2x4: left-col pins (5, 7) hug LEFT edge -> go around top/gap; right-col pins (3, 4) exit RIGHT straight
            if w["pin"] == 5:
                # KL15 top-left -> exit cleanly along horizontal gap between row 0 and row 1 to right edge!
                gy = cy + 20.0
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 16:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            elif w["pin"] == 7:
                # CAN0_H row 2 left -> horizontal gap between row 2 and row 3 to right!
                gy = cy + 20.5
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 16:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            else:
                parts.append(
                    f'<path d="M {rx:.1f},{cy:.1f} L {lx:.1f},{cy:.1f} '
                    f'L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
        parts.append(f'<circle cx="{tx:.1f}" cy="{ty:.1f}" r="3" fill="{col}"/>')

    # MPC wires
    for idx, w in enumerate(mpc_wires):
        cx, cy, rx, _ = mpc_anc[w["pin"]]
        tx, ty = _con2_pin_xy(w["con2"])
        lx = mpc_lanes[len(mpc_wires) - 1 - idx]
        col = COLORS[w["color"]]
        dash = ' stroke-dasharray="5,3"' if w.get("dashed") else ""
        if spec["id"] in ("han_20_21_8pin", "yuan_plus_atto3_8pin"):
            if w["pin"] in (1, 2, 3, 4):
                # Exit strictly inside horizontal gap between row 0 and row 1 (ZERO overlap with title or cells!)
                gy = mpc_gap_top + 2.5 + (idx - 2) * 4.8 if idx >= 2 else mpc_gap_top + 2.5
                top_slot = [mpc_gap_top + 2.8, mpc_gap_top + 7.4, mpc_gap_top + 12.0, mpc_gap_top + 16.6]
                slot_idx = {4: 0, 3: 1, 2: 2, 1: 3}[w["pin"]]
                gy = top_slot[slot_idx]
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            else:
                # Bottom row pins 7, 8 exit strictly BELOW MPC box
                by = mpc_y + mpc_h + 7 + (0 if w["pin"] == 7 else 6.5)
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{by:.1f} '
                    f'L {lx:.1f},{by:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
        elif spec["id"] == "qin_plus_dmi_12pin":
            if w["pin"] in (6, 5):
                gy = mpc_gap_top + (6.5 if w["pin"] == 6 else 13.5)
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            elif w["pin"] == 7:
                # bottom row rightmost cell exits straight RIGHT to its lane
                parts.append(
                    f'<path d="M {rx:.1f},{cy:.1f} L {lx:.1f},{cy:.1f} '
                    f'L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            else:
                # bottom row pins 12 (col 1), 11 (col 2), 10 (col 3) exit BELOW MPC box
                by_slot = {12: 6.0, 11: 12.0, 10: 18.0}
                by = mpc_y + mpc_h + by_slot[w["pin"]]
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{by:.1f} '
                    f'L {lx:.1f},{by:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
        elif spec["id"] == "tang_songpro_16pin":
            if w["pin"] in (4, 6, 7, 8):
                top_slot = {8: mpc_gap_top + 2.8, 7: mpc_gap_top + 7.4, 6: mpc_gap_top + 12.0, 4: mpc_gap_top + 16.6}
                gy = top_slot[w["pin"]]
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            else:
                by = mpc_y + mpc_h + 7 + (0 if w["pin"] == 14 else 6.5)
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 21:.1f} L {cx:.1f},{by:.1f} '
                    f'L {lx:.1f},{by:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
        else:
            # Song PLUS vertical 2x4 MPC (left col: 1,2,3,4; right col: 5,6,7,8)
            if w["pin"] == 3:
                gy = cy + 20.5
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 16:.1f} L {cx:.1f},{gy:.1f} '
                    f'L {lx:.1f},{gy:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            elif w["pin"] == 4:
                by = mpc_y + mpc_h + 7
                parts.append(
                    f'<path d="M {cx:.1f},{cy + 16:.1f} L {cx:.1f},{by:.1f} '
                    f'L {lx:.1f},{by:.1f} L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
            else:
                parts.append(
                    f'<path d="M {rx:.1f},{cy:.1f} L {lx:.1f},{cy:.1f} '
                    f'L {lx:.1f},{ty:.1f} L {tx:.1f},{ty:.1f}" '
                    f'fill="none" stroke="{col}" stroke-width="2.0" stroke-linejoin="round"{dash}/>'
                )
        parts.append(f'<circle cx="{tx:.1f}" cy="{ty:.1f}" r="3" fill="{col}"/>')

    # Optional +12V dashed callout arrows for Qin PLUS 12-pin (clear horizontal band at CON2 pins 12 & 14)
    if spec["id"] == "qin_plus_dmi_12pin":
        mx = mb_x + mb_w
        for p12_pin, p12_lbl in [(12, "+12V常电"), (14, "+12V(并联)")]:
            tx, ty = _con2_pin_xy(p12_pin)
            parts.append(
                f'<line x1="{mx:.1f}" y1="{ty:.1f}" x2="{tx - 4:.1f}" y2="{ty:.1f}" '
                f'stroke="{COLORS["p12v"]}" stroke-width="1.8" stroke-dasharray="5,3"/>'
                f'<polygon points="{tx - 1:.1f},{ty:.1f} {tx - 8:.1f},{ty - 3.5:.1f} {tx - 8:.1f},{ty + 3.5:.1f}" '
                f'fill="{COLORS["p12v"]}"/>'
                f'<text x="{(mx + tx)/2 - 14:.1f}" y="{ty - 5:.1f}" font-size="7.8" font-weight="700" '
                f'fill="{COLORS["p12v"]}" text-anchor="middle">{p12_lbl}</text>'
            )

    # Termination 3/5 box (top-right inside SVG)
    t35 = spec["term_3_5"]
    t35_c = "#d97706" if t35["shorted"] else "#64748b"
    t35_bg = "#fffbeb" if t35["shorted"] else "#f8fafc"
    t35_dash = "" if t35["shorted"] else ' stroke-dasharray="5,3"'
    if t35["shorted"]:
        # Visual jumper loop connecting pin 3 (535,151) and pin 5 (535,197)
        parts.append(
            f'<path d="M 535,151 L 606,151 L 606,197 L 535,197" fill="none" stroke="#d97706" stroke-width="2.5" stroke-linejoin="round"/>'
            f'<circle cx="535" cy="151" r="3" fill="#d97706"/><circle cx="535" cy="197" r="3" fill="#d97706"/>'
        )
    else:
        parts.append(
            f'<path d="M 594,151 L 608,151 L 608,197 L 594,197" fill="none" stroke="#94a3b8" stroke-width="1.2" stroke-dasharray="3,2"/>'
        )
    parts.append(f'<line x1="608" y1="174" x2="624" y2="174" stroke="{t35_c}" stroke-width="1.2" stroke-dasharray="3,2"/>')
    parts.append(f'<rect x="624" y="122" width="234" height="104" rx="7" fill="{t35_bg}" stroke="{t35_c}" stroke-width="1.5"{t35_dash}/>')
    parts.append(f'<text x="635" y="142" font-size="11" font-weight="800" fill="{t35_c}">{html.escape(t35["title"])}</text>')
    for i, line in enumerate(t35["lines"]):
        parts.append(f'<text x="635" y="{161 + i*16.5}" font-size="9.2" fill="#334155">{html.escape(line)}</text>')

    # 5pin CON1 mini block (middle-right inside SVG)
    parts.append('<rect x="624" y="256" width="234" height="260" rx="7" fill="#f8fafc" stroke="#475569" stroke-width="1.4"/>')
    parts.append('<text x="741" y="276" font-size="11.5" font-weight="800" fill="#0f172a" text-anchor="middle">黑熊 5pin (CON1)</text>')
    parts.append('<text x="741" y="290" font-size="8.7" fill="#64748b" text-anchor="middle">无需跳线，直接按需挑脚</text>')
    con1_items = [
        (1, "GND (公共地线)", "接 5V 或 12V 设备均需共地", "#1e293b", "#f1f5f9"),
        (2, "USB_D+ (数据正)", "经 R21(22Ω) 接主机 USB", "#2563eb", "#eff6ff"),
        (3, "USB_D- (数据负)", "经 R20(22Ω) 接主机 USB", "#2563eb", "#eff6ff"),
        (4, "USB_PWR (5V)", "U1 限流输出 / 桌上反灌调试", "#059669", "#ecfdf5"),
        (5, "POWER_+12V (12V直通)", "严禁误接 5V 设备/USB 口！", "#dc2626", "#fef2f2"),
    ]
    for i, (num, title, desc, c, bg) in enumerate(con1_items):
        cy = 300 + i * 33
        parts.append(f'<rect x="636" y="{cy}" width="26" height="26" rx="4" fill="{bg}" stroke="{c}" stroke-width="1.4"/>')
        parts.append(f'<text x="649" y="{cy + 17}" font-size="11" font-weight="800" fill="{c}" text-anchor="middle">{num}</text>')
        parts.append(f'<text x="670" y="{cy + 11}" font-size="9.5" font-weight="800" fill="{c}">{html.escape(title)}</text>')
        parts.append(f'<text x="670" y="{cy + 23}" font-size="8.2" fill="#475569">{html.escape(desc)}</text>')
    # CON1 pin 5 live-12V alert box
    parts.append('<rect x="634" y="468" width="214" height="40" rx="5" fill="#fef2f2" stroke="#dc2626" stroke-width="1.2"/>')
    parts.append('<text x="642" y="481" font-size="8.3" font-weight="800" fill="#b91c1c">▲ 5 脚带电提醒（含方案 A）：</text>')
    parts.append('<text x="642" y="493" font-size="7.8" fill="#7f1d1d">• 即使不接 12/14，上电后 IGN 经 CR1 仍带 12V</text>')
    parts.append('<text x="642" y="503" font-size="7.8" fill="#7f1d1d">• 不用务必退针或彻底热缩绝缘，严禁反灌拉继电器</text>')

    # Termination 23/25 box (bottom-right inside SVG)
    t23 = spec["term_23_25"]
    t23_c = "#d97706" if t23["shorted"] else "#64748b"
    t23_bg = "#fffbeb" if t23["shorted"] else "#f8fafc"
    t23_dash = "" if t23["shorted"] else ' stroke-dasharray="5,3"'
    if t23["shorted"]:
        parts.append(
            f'<path d="M 535,611 L 606,611 L 606,657 L 535,657" fill="none" stroke="#d97706" stroke-width="2.5" stroke-linejoin="round"/>'
            f'<circle cx="535" cy="611" r="3" fill="#d97706"/><circle cx="535" cy="657" r="3" fill="#d97706"/>'
        )
    else:
        parts.append(
            f'<path d="M 594,611 L 608,611 L 608,657 L 594,657" fill="none" stroke="#94a3b8" stroke-width="1.2" stroke-dasharray="3,2"/>'
        )
    parts.append(f'<line x1="608" y1="634" x2="624" y2="634" stroke="{t23_c}" stroke-width="1.2" stroke-dasharray="3,2"/>')
    parts.append(f'<rect x="624" y="582" width="234" height="104" rx="7" fill="{t23_bg}" stroke="{t23_c}" stroke-width="1.5"{t23_dash}/>')
    parts.append(f'<text x="635" y="602" font-size="11" font-weight="800" fill="{t23_c}">{html.escape(t23["title"])}</text>')
    for i, line in enumerate(t23["lines"]):
        parts.append(f'<text x="635" y="{621 + i*16.5}" font-size="9.2" fill="#334155">{html.escape(line)}</text>')

    # Legend bar at bottom of SVG (evenly spaced x positions so all 7 fit inside 844px)
    parts.append('<rect x="14" y="718" width="844" height="44" rx="6" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1"/>')
    leg_items = [
        ("can_h", "底盘 CAN-H (断开)", 24),
        ("can_l", "底盘 CAN-L / 短接", 148),
        ("can1_h", "私/雷达 CAN1-H", 274),
        ("can1_l", "私/雷达 CAN1-L", 390),
        ("ign", "IGN / IG1 / Wakeup", 506),
        ("gnd", "GND (1↔26直通)", 630),
        ("p12v", "KL15 / +12V", 748),
    ]
    for ck, txt, lx in leg_items:
        parts.append(f'<line x1="{lx}" y1="734" x2="{lx+16}" y2="734" stroke="{COLORS[ck]}" stroke-width="2.5"/>')
        parts.append(f'<text x="{lx+20}" y="737" font-size="8.4" font-weight="700" fill="#1e293b">{html.escape(txt)}</text>')
    parts.append(f'<text x="24" y="754" font-size="8.3" fill="#475569">注：{html.escape(spec["legend_extra"])}  |  本线束仅截断 MPC 底盘网（横向 + 原车 ACC 纵向）。</text>')

    parts.append("</svg>")
    return "\n".join(parts)


def render_html(spec: dict) -> str:
    badges_html = "".join(
        f'<span class="badge">{html.escape(b)}</span>' for b in spec["badges"]
    )
    rows_html = []
    for idx, (pin, sig, tgt, desc) in enumerate(spec["table_rows"]):
        bg = "#f8fafc" if idx % 2 == 1 else "#ffffff"
        rows_html.append(
            f'<tr style="background:{bg}">'
            f'<td class="c-pin">{html.escape(pin)}</td>'
            f'<td class="c-sig">{html.escape(sig)}</td>'
            f'<td class="c-tgt">{html.escape(tgt)}</td>'
            f'<td class="c-desc">{html.escape(desc)}</td>'
            f'</tr>'
        )
    steps_html = "".join(
        f'<div class="step"><span class="step-tag">{html.escape(t)}</span>{html.escape(d)}</div>'
        for t, d in spec["multimeter_steps"]
    )
    safety_html = "<br/>".join(html.escape(s) for s in spec["safety_banner"])

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<style>
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    width: 1600px;
    height: 930px;
    overflow: hidden;
    background: #ffffff;
    font-family: -apple-system, BlinkMacSystemFont, "PingFang SC", "Hiragino Sans GB", "Microsoft YaHei", sans-serif;
    color: #0f172a;
    padding: 14px 18px 12px 18px;
    display: flex;
    flex-direction: column;
    justify-content: space-between;
  }}
  .header {{
    display: flex;
    align-items: center;
    justify-content: space-between;
    border-bottom: 2.5px solid #0f172a;
    padding-bottom: 7px;
    margin-bottom: 8px;
  }}
  .header-left {{ display: flex; align-items: center; gap: 10px; }}
  .title {{ font-size: 20px; font-weight: 800; letter-spacing: 0.2px; }}
  .badge {{
    font-size: 10.5px;
    font-weight: 700;
    color: #1d4ed8;
    background: #eff6ff;
    border: 1px solid #93c5fd;
    border-radius: 99px;
    padding: 2px 9px;
  }}
  .header-right {{ text-align: right; line-height: 1.35; flex-shrink: 0; }}
  .repo-url {{ font-size: 10.5px; font-weight: 700; color: #1d4ed8; }}
  .source {{ font-size: 9.8px; color: #475569; }}
  .main {{
    display: flex;
    gap: 14px;
    flex: 1;
    min-height: 0;
  }}
  .left-col {{
    width: 874px;
    flex-shrink: 0;
    border: 1px solid #e2e8f0;
    border-radius: 8px;
    padding: 2px;
    background: #ffffff;
    display: flex;
    align-items: center;
    justify-content: center;
  }}
  .right-col {{
    flex: 1;
    display: flex;
    flex-direction: column;
    justify-content: space-between;
    gap: 8px;
  }}
  .sec-title {{
    font-size: 12.5px;
    font-weight: 800;
    color: #0f172a;
    margin-bottom: 4px;
    padding-left: 6px;
    border-left: 3.5px solid #0f172a;
  }}
  table {{
    width: 100%;
    border-collapse: collapse;
    font-size: 10.1px;
    border: 1px solid #cbd5e1;
  }}
  th {{
    background: #0f172a;
    color: #ffffff;
    font-weight: 700;
    padding: 6px 7px;
    text-align: left;
    font-size: 10.3px;
  }}
  td {{
    padding: 6.2px 7px;
    border-bottom: 1px solid #e2e8f0;
    vertical-align: middle;
    line-height: 1.32;
  }}
  .c-pin {{ font-weight: 800; text-align: center; width: 64px; white-space: nowrap; }}
  .c-sig {{ font-weight: 700; width: 88px; white-space: nowrap; }}
  .c-tgt {{ width: 138px; font-weight: 600; color: #1e293b; }}
  .c-desc {{ color: #334155; }}
  .meter-box {{
    border: 1.6px solid #dc2626;
    background: #fef2f2;
    border-radius: 7px;
    padding: 8px 10px;
  }}
  .meter-title {{
    font-size: 12px;
    font-weight: 800;
    color: #b91c1c;
    margin-bottom: 5px;
  }}
  .step {{
    font-size: 9.7px;
    line-height: 1.42;
    color: #7f1d1d;
    margin-bottom: 3px;
  }}
  .step-tag {{
    display: inline-block;
    font-weight: 800;
    color: #ffffff;
    background: #dc2626;
    border-radius: 3px;
    padding: 0 5px;
    margin-right: 5px;
    font-size: 9px;
  }}
  .safety {{
    margin-top: 8px;
    border: 1.5px solid #dc2626;
    background: #fef2f2;
    border-radius: 6px;
    padding: 6px 12px;
    font-size: 9.5px;
    line-height: 1.42;
    color: #991b1b;
    font-weight: 600;
  }}
</style>
</head>
<body>
  <div class="header">
    <div class="header-left">
      <div class="title">{html.escape(spec["title"])}</div>
      {badges_html}
    </div>
    <div class="header-right">
      <div class="repo-url">开源仓库：https://github.com/yanwuu/OpenBYDBC</div>
      <div class="source">{html.escape(spec["source_note"])}</div>
    </div>
  </div>
  <div class="main">
    <div class="left-col">{build_svg(spec)}</div>
    <div class="right-col">
      <div>
        <div class="sec-title">一、黑熊 26 针 CON2 逐孔接线对照表（Molex 官方奇偶编号）</div>
        <table>
          <thead><tr><th style="text-align:center">黑熊脚</th><th>信号定义</th><th>车端对应</th><th>接线说明与核查要点</th></tr></thead>
          <tbody>{"".join(rows_html)}</tbody>
        </table>
      </div>
      <div>
        <div class="sec-title">二、黑熊 5pin CON1 接口定义（无需跳线，直接按需挑脚）</div>
        <table>
          <thead><tr><th style="text-align:center">CON1脚</th><th>原理图网络</th><th>功能与接法</th></tr></thead>
          <tbody>
            <tr><td class="c-pin">1 脚</td><td class="c-sig">POWER_GND</td><td class="c-desc">公共地线（接 5V 或 12V 设备均需共地）</td></tr>
            <tr style="background:#f8fafc"><td class="c-pin">2 / 3 脚</td><td class="c-sig">USB D+ / D-</td><td class="c-desc">2脚 = D+（经 R21 22Ω），3脚 = D-（经 R20 22Ω）</td></tr>
            <tr><td class="c-pin">4 脚</td><td class="c-sig" style="color:#059669">USB_PWR (5V)</td><td class="c-desc">5V 输出（U1 AP22615 限流）；仅桌上刷机可经 D10 反灌调试</td></tr>
            <tr style="background:#fef2f2"><td class="c-pin" style="color:#b91c1c">5 脚</td><td class="c-sig" style="color:#b91c1c">POWER_+12V</td><td class="c-desc">12V 直通轨（方案 A 上电后仍带 12V，不用务必退针/绝缘，严禁误接 5V）</td></tr>
          </tbody>
        </table>
      </div>
      <div class="meter-box">
        <div class="meter-title">三、上车通电前万用表 3 步必测（保命底线）</div>
        {steps_html}
      </div>
    </div>
  </div>
  <div class="safety">【安全底线】<br/>{safety_html}</div>
</body>
</html>
"""


def render_png(spec: dict) -> Path:
    if not Path(CHROME_BIN).exists():
        raise RuntimeError(f"Google Chrome not found at {CHROME_BIN}")
    out_png = HARNESS_DIR / spec["png_file"]
    with tempfile.NamedTemporaryFile(mode="w", suffix=".html", encoding="utf-8", delete=False) as tf:
        tf.write(render_html(spec))
        tmp_html = Path(tf.name)
    try:
        cmd = [
            CHROME_BIN,
            "--headless=new",
            "--disable-gpu",
            "--no-sandbox",
            "--hide-scrollbars",
            "--window-size=1600,930",
            "--force-device-scale-factor=2",
            f"--screenshot={out_png}",
            tmp_html.as_uri(),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=45)
        if res.returncode != 0 or not out_png.exists():
            raise RuntimeError(f"Chrome screenshot failed for {spec['id']}: {res.stderr[-500:]}")
        print(f"[RENDER OK] {out_png} ({out_png.stat().st_size // 1024} KB)")
        return out_png
    finally:
        tmp_html.unlink(missing_ok=True)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--validate-only", action="store_true")
    ap.add_argument("--verify-md", action="store_true")
    ap.add_argument("--render", action="store_true")
    ap.add_argument("--only", help="Only render the specified harness spec id")
    args = ap.parse_args()

    specs = get_specs()
    validate_specs(specs)
    if args.verify_md:
        verify_markdown_tables(specs)
    if args.render:
        targets = [s for s in specs if not args.only or s["id"] == args.only]
        if args.only and not targets:
            raise ValueError(f"Unknown spec id for --only: {args.only}")
        for s in targets:
            render_png(s)
    if not (args.validate_only or args.verify_md or args.render):
        ap.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
