# OpenBYDBC 车型支持矩阵（实验参考）

共收录 **17 款** 去重后的比亚迪车型配置（**1 款** A 平台实测基线 + **16 款** 唯一独立 CAN 指纹的 B/C 平台车型，**零重复指纹、零占位虚构年款**）。所有非基线条目均为离线整理与仿真校验状态，**请勿未经封闭场地核验直接上路**。

## A 平台（`0xEA/0xEB` 力矩 + `0x316` 仪表 + `0x32E` 纵向，共 1 款）

| 车型标识 (`CAR`) | 协议平台 | 参考 DBC | 指纹 / 匹配方式 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- |
| `BYD_QIN_PLUS_DMI_21`（含驱逐舰 05 同平台） | A (`0xEA/0xEB`) | `byd_qzj05.dbc` | 101 / 95 msgs | 已实车测试（12-21 基线） |

## B 平台（`0x316` 力矩 + `0x318` 回传 + `0x32E` 纵向，共 10 款）

| 车型标识 (`CAR`) | 协议平台 | 参考 DBC | 独立 CAN 指纹数 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- |
| `BYD_HAN_DM_20` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 73 msgs | 实验代码（未实车验证） |
| `BYD_HAN_EV_20` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 128 msgs | 实验代码（未实车验证） |
| `BYD_TANG_DM` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 192 msgs | 实验代码（未实车验证） |
| `BYD_TANG_DMI` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 174 msgs | 实验代码（未实车验证） |
| `BYD_TANG_DMP` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 183 msgs | 实验代码（未实车验证） |
| `BYD_SONG_PLUS_DMI_21` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 103 / 105 / 109 msgs | 实验代码（未实车验证） |
| `BYD_SONG_PLUS_DMI_22` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 205 msgs | 实验代码（未实车验证） |
| `BYD_SONG_PLUS_DMI_23` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 204 msgs | 实验代码（未实车验证） |
| `BYD_SONG_PRO_DMI` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 101 msgs | 实验代码（未实车验证） |
| `BYD_YUAN_PLUS_EV` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 91 msgs | 实验代码（未实车验证） |

## C 平台（`0x1E2` 转角 + `0x1FC` 回传 + `0x32E` 纵向，共 6 款）

| 车型标识 (`CAR`) | 协议平台 | 参考 DBC | 独立 CAN 指纹数 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- |
| `BYD_SEAL_23` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 78 msgs | 实验代码（未实车验证） |
| `BYD_SEAL_06_DMI` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 131 msgs | 实验代码（未实车验证） |
| `BYD_QIN_L_DMI` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 130 msgs | 实验代码（未实车验证） |
| `BYD_FRIGATE_07_DMI` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 87 msgs | 实验代码（未实车验证） |
| `BYD_TENGSHI_D9_22` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 96 msgs | 实验代码（未实车验证） |
| `BYD_TENGSHI_D9_24` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 92 msgs | 实验代码（未实车验证） |

> 需要新增实车指纹或反馈测试结果，请直接使用仓库的 Issue 模板并参考 [CONTRIBUTING.md](CONTRIBUTING.md)。
