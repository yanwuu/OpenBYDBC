# OpenBYDBC 车型支持矩阵（实验参考）

共整理 **48 款** 比亚迪年款配置（其中 **41 款**含去重 CAN 指纹，**7 款**默认 `dashcamOnly=True` 待补指纹）。所有条目均为离线整理与仿真校验状态，**请勿未经封闭场地核验直接上路**。

## A 平台（`0xEA/0xEB` 力矩 + `0x316` 仪表 + `0x32E` 纵向，共 5 款）

| 车型标识 (`CAR`) | 协议平台 | 参考 DBC | CAN 指纹 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- |
| `BYD_QIN_PLUS_DMI_21` | A (`0xEA/0xEB`) | `byd_qzj05.dbc` | 已收录 | 实验/秦基线参考 |
| `BYD_QIN_PLUS_DMI_22` | A (`0xEA/0xEB`) | `byd_qzj05.dbc` | 已收录 | 实验/秦基线参考 |
| `BYD_QIN_PLUS_DMI_23` | A (`0xEA/0xEB`) | `byd_qzj05.dbc` | 已收录 | 实验/秦基线参考 |
| `BYD_QIN_PLUS_DMI_24` | A (`0xEA/0xEB`) | `byd_qzj05.dbc` | 已收录 | 实验/秦基线参考 |
| `BYD_QIN_PLUS_DMI_25` | A (`0xEA/0xEB`) | `byd_qzj05.dbc` | 已收录 | 实验/秦基线参考 |

## B 平台（`0x316` 力矩 + `0x318` 回传 + `0x32E` 纵向，共 32 款）

| 车型标识 (`CAR`) | 协议平台 | 参考 DBC | CAN 指纹 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- |
| `BYD_HAN_DM_20` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_HAN_EV_20` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_HAN_DMI_21` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_HAN_DMI_22` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_HAN_DMI_22R` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 待采集 (`dashcamOnly`) | 实验代码（未实车验证） |
| `BYD_HAN_DMI_23` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_HAN_DMI_24` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_HAN_DMI_25` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TANG_DM` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TANG_DMI_21` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TANG_DMI_22` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TANG_DMI_23` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TANG_DMI_24` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TANG_DMI_25` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TANG_DMP_22` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TANG_DMP_23` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PLUS_DMI_21` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PLUS_DMI_22` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PLUS_DMI_23` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PLUS_DMI_24` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PLUS_DMI_25` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PRO_DMI_21` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PRO_DMI_22` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PRO_DMI_23` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PRO_DMI_24` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_PRO_DMI_25` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_YUAN_PLUS_DMI_21` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_YUAN_PLUS_DMI_22` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_YUAN_PLUS_DMI_23` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_YUAN_PLUS_DMI_24` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_YUAN_PLUS_DMI_25` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_QIN_PRO` | B (`0x316/0x318`) | `byd_generic_pt.dbc` | 待采集 (`dashcamOnly`) | 实验代码（未实车验证） |

## C 平台（`0x1E2` 转角 + `0x1FC` 回传 + `0x32E` 纵向，共 11 款）

| 车型标识 (`CAR`) | 协议平台 | 参考 DBC | CAN 指纹 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- |
| `BYD_HAN_DMI_22J` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 待采集 (`dashcamOnly`) | 实验代码（未实车验证） |
| `BYD_SEAL_23` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SEAL_EV_22` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 待采集 (`dashcamOnly`) | 实验代码（未实车验证） |
| `BYD_SEAL_06_DMI` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SEAL_07_DMI` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 待采集 (`dashcamOnly`) | 实验代码（未实车验证） |
| `BYD_QIN_L_DMI` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_SONG_L_DMI_24` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 待采集 (`dashcamOnly`) | 实验代码（未实车验证） |
| `BYD_FRIGATE_07_DMI` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TENGSHI_D9_22` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |
| `BYD_TENGSHI_D9_22R` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 待采集 (`dashcamOnly`) | 实验代码（未实车验证） |
| `BYD_TENGSHI_D9_24` | C (`0x1E2/0x1FC`) | `byd_generic_pt.dbc` | 已收录 | 实验代码（未实车验证） |

> 需要补充指纹或反馈实车测试结果，请直接使用仓库的 Issue 模板并参考 [CONTRIBUTING.md](CONTRIBUTING.md)。
