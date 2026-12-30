# OpenBYDBC

[English](README.md) | **简体中文**

面向 openpilot / Sunnypilot 的比亚迪开源控车实验代码整理仓库，包含 DBC 协议库、Panda 安全层与无损黑熊线束制作文档。

> [!WARNING]
> **重要声明 / 免责提示（请务必先阅读）**
> - 本仓库所有代码、DBC、安全层配置与实验版线束资料均为**实验性内容，仅供学习、研究与参考**。
> - 仓库内的大量整理、去重、合并与重构工作由 **AI 辅助完成，未经实车全面验证**，部分 DBC 的缩放系数、偏移量、报文定义或控制逻辑可能存在误差甚至安全隐患。
> - 目前仅 **A 平台（`BYD_QIN_PLUS_DMI_21` 及同源驱逐舰 05）** 已实车测试并作为基线。**请勿直接刷入实车上路使用**，如需调试务必在封闭安全场地核对每条 CAN 报文、安全阈值与退出逻辑，并自行承担全部风险。

---

## 一、开源初衷与致谢

开源这个仓库的目的很简单：**希望能让更多人更低门槛地研究和实现比亚迪车型控车**，把分散在不同分支、不同车型里的 CAN 报文、安全校验、控车逻辑与线束接线图梳理成清晰可读、可交叉验证的明文结构，方便大家继续验证与共建。

本项目并非凭空创造，而是**站在巨人的肩膀上**整理而成——衷心感谢 comma.ai（`openpilot` / `opendbc` / `panda`）、Kommu AI（[`kommuai/opendbc`](https://github.com/kommuai/opendbc) 与 [`kommuai/bukapilot`](https://github.com/kommuai/bukapilot)，MIT 协议；参考了其 BYD CAN-FD 毫米波雷达逆向经验、角度控安全边界思路及新款比亚迪平台资料，详见 [docs/KOMMU_REFERENCE_BACKLOG.md](docs/KOMMU_REFERENCE_BACKLOG.md)）以及所有比亚迪开源社区前辈和贡献者在逆向协议、DBC 维护、指纹采集与实车适配上的长期积累。

---

## 二、控车逻辑大类说明

仓库将比亚迪全系控车逻辑归纳为 **4 大核心模块**，并按底层转向协议划分为 **A / B / C 三个平台**：

### 1. 横向控制逻辑（按平台分 3 类）

| 平台 | 控制模式 | 核心控车逻辑 | 适用车型方向 |
| :--- | :--- | :--- | :--- |
| **A 平台（秦系）** | 力矩控制（`Driver Limited`） | 发送 `0xEB` 力矩指令（上限 `±1000`），通过 Panda `fwd_transform` 在总线 `2 -> 0` 转发时覆写载荷、保留原车计数器并重算 Checksum；同步用 `0x316` 控制仪表 LKA 状态 | 秦 PLUS DM-i 21、驱逐舰 05（已实测） |
| **B 平台（汉/唐/宋/元）** | 力矩控制（`Motor Limited`） | 拦截原车 MPC 的 `0x316` 并由 OP 重发力矩指令（上限 `±300`）；同时向 MPC 回传伪造的 `0x318` 防止触发 EPS/MPC 故障码（DTC），保留原车 AEB | 汉 DM/EV、唐 DM/DM-i/DM-p、宋 PLUS/PRO DM-i、元 PLUS EV |
| **C 平台（海豹/新一代 e3.0）** | 转角控制（`Angle Control`） | 拦截原车 `0x1E2` 并由 OP 下发目标方向盘转角（`0.1 deg/bit` + 按车速分段角速率限幅）；同时向 MPC 回传伪造的 `0x1FC` 防 DTC | 海豹 23 / 06 DM-i、秦 L DM-i、护卫舰 07 DM-i、腾势 D9 |

### 2. 纵向控制逻辑（2 种模式）

- **原车 ACC 透传（默认）**：不拦截原车 `0x32E`，由原车 ACC 负责跟车加减速。
- **OP 独立纵向（`FLAG_LONG_CONTROL`）**：拦截原车 `0x32E` 并由 OP 下发目标加速度（`AccelCmd`）、舒适带（`ComfortBandUpper/Lower`）及 Jerk 上下限，支持静止驻车与起步恢复；**严禁放行 `0x3B0` 模拟方向盘按键**。

### 3. Panda 硬件安全层逻辑（`opendbc/safety/modes/byd.h`）

- **RX 状态监控**：监听 `0x342`（油门/刹车）、`0x121`（车速）、`0x32D`（巡航激活态）以及各平台 EPS 反馈（`0xEA` / `0x318` / `0x1FC`）。
- **TX 安全守卫**：未激活巡航拒发控制帧；强制校验力矩/转角上限、`0xEB` 畸形帧结构、`0x32E` 加速度上限（`raw <= 140`）与 Checksum，且严格收紧 TX 白名单。

---

## 三、CAN 报文大类清单

### 1. 横向转向与 EPS 反馈类

| CAN ID | 报文名称 | 方向（相对 OP） | 适用平台 | 核心信号与用途 |
| :--- | :--- | :--- | :--- | :--- |
| `0x0EA` (234) | `STEERING_TORQUE` | RX (Bus 0) | A | 秦系手力矩（`DRIVER_TORQUE`）、EPS 输出力矩与激活状态 |
| `0x0EB` (235) | `STEERING_MODULE_LKAS` | TX (Bus 0) | A | 秦系横向力矩下发指令（Panda `fwd_transform` 透传改写） |
| `0x11F` (287) | `EPS` / `STEER_MODULE_2` | RX (Bus 0) | A / B / C | 方向盘当前转角（`0.1 deg/bit`）与角速度/手力矩 |
| `0x1E2` (482) | `ACC_MPC_STATE_SEAL` / `STEERING_MODULE_ADAS` | TX (Bus 0) / RX (Bus 2) | C / ATTO 3 | C 平台目标转角指令（`0.1 deg/bit`）、角速率/力矩限幅与激活位 |
| `0x1FC` (508) | `ACC_EPS_STATE_SEAL` / `STEERING_TORQUE` | RX (Bus 0) / TX (Bus 2) | C / ATTO 3 | C 平台 EPS 转角反馈、手力矩、主电机力矩与防 DTC 伪造回传 |
| `0x316` (790) | `ACC_MPC_STATE` / `LKAS_HUD_ADAS` | TX (Bus 0) / RX (Bus 2) | A / B / C | B 平台横向力矩指令（`LKAS_Output`）；A/C 平台仪表 LKA 图标、车道线与限速 TSR |
| `0x318` (792) | `ACC_EPS_STATE` | RX (Bus 0) / TX (Bus 2) | B | B 平台 EPS 主力矩、手力矩、故障告警与防 DTC 伪造回传 |

### 2. 纵向 ACC 与雷达感知类

| CAN ID | 报文名称 | 方向（相对 OP） | 适用平台 | 核心信号与用途 |
| :--- | :--- | :--- | :--- | :--- |
| `0x32D` (813) | `ACC_HUD_ADAS` | RX (Bus 2) | A / B / C | 巡航状态（`AccState` / `ACC_CONTROLLABLE_AND_ON`）、设定车速（`0.5 kph/bit`）、跟车时距 |
| `0x32E` (814) | `ACC_CMD` | TX (Bus 0) / RX (Bus 2) | A / B / C | 纵向加速度请求（国内 `ComfortBand/Jerk` 版；官方 `byd_atto3` 为 `DECEL/ACCEL_FACTOR` 版） |
| `0x32F` (815) | `ACC_AEB` | RX (Bus 2) | A / B / C | 原车 AEB 报文计数与状态 |
| `0x374` (884) | `RADAR_MRR` | RX (Bus 2) | B | 前向毫米波雷达主目标距离与横向偏移 |
| `0x351`–`0x354` | `RADAR_TRACK_351..354` | RX (Bus 1) | B（汉/唐雷达） | 外置雷达多目标距离、横向位置与相对速度（`byd_tangdm_radar.dbc`） |

### 3. 底盘传感与车速/踏板类

| CAN ID | 报文名称 | 方向（相对 OP） | 适用平台 | 核心信号与用途 |
| :--- | :--- | :--- | :--- | :--- |
| `0x121` (289) | `CARSPEED` / `ESC` | RX (Bus 0) | A / B / C | 车辆仪表/底盘参考车速 |
| `0x122` (290) | `WHEEL_SPEED` | RX (Bus 0) | A / ATTO 3 | 四轮轮速（FL / FR / RL / RR） |
| `0x1F0` (496) | `WHEELSPEED_CLEAN` | RX (Bus 0) | ATTO 3 (e3.0) | 滤波后干净车速（`0.1 kph/bit`） |
| `0x220` (544) | `BRAKE_APPLIED` | RX (Bus 0) | A | 秦系制动状态信号 |
| `0x222` (546) | `YAW_RATE` | RX (Bus 0) | A / B / C | Bosch ESP 横摆角速度与零偏（`rad/s`） |
| `0x223` (547) | `AXAY` | RX (Bus 0) | A / B / C | Bosch ESP 纵向/横向加速度与零偏（`m/s²`） |
| `0x242` (578) | `DRIVE_STATE` | RX (Bus 0) | A / B / C | 挡位（P / R / N / D）、制动开关与原始油门 |
| `0x342` (834) | `PEDAL` | RX (Bus 0) | A / B / C | 加速踏板与制动踏板百分比（`0–100%`） |

### 4. 车身交互、按键与盲区类

| CAN ID | 报文名称 | 方向（相对 OP） | 适用平台 | 核心信号与用途 |
| :--- | :--- | :--- | :--- | :--- |
| `0x055` (85) | `EPB` | RX (Bus 0) | A / B / C | 电子手刹激活状态 |
| `0x12D` (301) | `BCM` | RX (Bus 0) | B / C | 四门/尾门开关、主副驾安全带与刹车灯 |
| `0x133` (307) | `STALKS` | RX (Bus 0) | A / B / C | 左右转向灯、大灯与远光灯拨杆状态 |
| `0x294` (660) | `METER_CLUSTER` / `BELT` | RX (Bus 0) | A / B / C | 仪表安全带与车门状态 |
| `0x3B0` (944) | `PCM_BUTTONS` | RX (Bus 0) | A / B / C | 方向盘巡航/间距/取消按键（**仅只读，禁止 TX**） |
| `0x418` (1048) | `BSM` / `BSD_RADAR` | RX (Bus 0) | A / B / C | 左右盲区监测接近告警 |

---

## 四、分支说明与 comma 官方 openpilot 1.0 兼容说明

本仓库目录、DBC 规范与 Panda 安全架构已对齐 `opendbc` 标准，并按两条分支维护：

- **`main` / `release/openbydbc`（当前分支）**：面向 **Sunnypilot 1.0 兼容版**，距离直接合入 comma 原版 openpilot 1.0 上游仍有 3 点差异：
  1. **Sunnypilot 扩展接口**：`carstate.py` / `carcontroller.py` / `radar_interface.py` 保留了 `CP_SP`、`ret_sp` 及 MADS 按键字段；
  2. **`cereal` 依赖**：`carstate.py` / `carcontroller.py` 中仍有少量 `messaging.SubMaster` 调用（comma 官方 `opendbc` 要求完全独立于 `cereal`）；
  3. **秦 A 平台 `fwd_transform` 与环境变量开关**：秦系为兼容原车计数器采用 Panda 透传改写，并保留了少量 `os.getenv` 开关。
- **`upstream-op1.0` 分支**：面向 **纯原版 comma.ai openpilot 1.0 / 独立 `opendbc`**，已彻底剥离所有 Sunnypilot 扩展接口与 `cereal`/`SubMaster` 依赖，并由 `tests/test_cross_verify.py` Layer 6 自动守卫。

---

## 五、当前支持车型一览（17 款去重独立配置）

所有条目均为零重复 CAN 指纹的独立配置（完整清单见 [MODELS.md](MODELS.md)）：

| 平台 | 车型标识 (`CAR`) | 协议与 DBC | 控制上限 / 转发方式 | 状态 |
| :--- | :--- | :--- | :--- | :--- |
| A | `BYD_QIN_PLUS_DMI_21`（含驱逐舰 05 同平台） | `0xEA/0xEB` (`byd_qzj05.dbc`) | 力矩 `±1000` / `fwd_transform` | 已实车测试（基线） |
| B | `BYD_HAN_DM_20` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (73) |
| B | `BYD_HAN_EV_20` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (128) |
| B | `BYD_TANG_DM` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (192) |
| B | `BYD_TANG_DMI` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (174) |
| B | `BYD_TANG_DMP` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (183) |
| B | `BYD_SONG_PLUS_DMI_21` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (103/105) |
| B | `BYD_SONG_PLUS_DMI_22` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (205) |
| B | `BYD_SONG_PLUS_DMI_23` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (204) |
| B | `BYD_SONG_PRO_DMI` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (101) |
| B | `BYD_YUAN_PLUS_EV` | `0x316/0x318` (`byd_generic_pt.dbc`) | 力矩 `±300` / 拦截重发 | 独立指纹 (91) |
| C | `BYD_SEAL_23` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | 转角 (`±3.0 Nm`) / 拦截重发 | 独立指纹 (78) |
| C | `BYD_SEAL_06_DMI` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | 转角 (`±3.0 Nm`) / 拦截重发 | 独立指纹 (131) |
| C | `BYD_QIN_L_DMI` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | 转角 (`±3.0 Nm`) / 拦截重发 | 独立指纹 (130) |
| C | `BYD_FRIGATE_07_DMI` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | 转角 (`±3.0 Nm`) / 拦截重发 | 独立指纹 (87) |
| C | `BYD_TENGSHI_D9_22` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | 转角 (`±3.0 Nm`) / 拦截重发 | 独立指纹 (96) |
| C | `BYD_TENGSHI_D9_24` | `0x1E2/0x1FC` (`byd_generic_pt.dbc`) | 转角 (`±3.0 Nm`) / 拦截重发 | 独立指纹 (92) |

> 注：表格中“独立指纹 (N)”的 N 为该车型去重后 CAN 指纹包含的报文 ID 数量；目前仅 A 平台（`BYD_QIN_PLUS_DMI_21` 及同源驱逐舰 05）已实车测试并作为基线，其余 16 款 B/C 平台均为离线仿真校验、待封闭场地实车回归。

---

## 六、无损硬件线束指南（`harness/`）

全部车型线束均采用黑熊主板 `CON2`（Molex 26 针官方奇偶交错编号）与 `CON1`（5pin）统一规格，由单源校验与渲染脚本 [generate_harness_diagrams.py](harness/scripts/generate_harness_diagrams.py) 自动校验并生成 `3200×1860` 高清接线图。建议先看按 **3 大插头胶壳体系**整理的选型导航页 **[harness/README.md](harness/README.md)**（拆罩看颜色与针数 5 秒定位），开发规范与审计记录见 [HARNESS_DEV_DOC.md](harness/HARNESS_DEV_DOC.md)。

| 胶壳大类 | 车型与 Konik 编号 | 料号与默认跳线 | 状态 | 指南与接线图 |
| :--- | :--- | :--- | :--- | :--- |
| **A 类：黑色 8 针（奔驰/TE）** | **汉 DM/EV（20–21款）**（`BYD-1`） | `A0255458826` / `0495450828`，`3↔5` | 实验版草稿（待测熄火 0V） | [指南](harness/han_20_21_8pin_openpilot.md) · [接线图](harness/汉_20_21款_8针_黑熊完整接线图_实验版.png) |
| **A 类：黑色 8 针（奔驰/TE）** | **元 PLUS / ATTO 3**（`BYD-2`） | 与汉同壳**异线序（严禁互插）**，`3↔5` | 实验版草稿（双源交叉核实） | [指南](harness/yuan_plus_atto3_8pin_openpilot.md) · [接线图](harness/元PLUS_ATTO3_8针_黑熊完整接线图_实验版.png) |
| **B 类：白色 TE TH/.025** | **宋 PLUS DM-i（23款）**（`BYD-4`） | 8 针（`TE 1376352-1` / `1565804-2`），`23↔25` | 实验版草稿（待测 `Wakeup`/`KL15`/阻值） | [指南](harness/song_plus_dmi_23_8pin_openpilot.md) · [接线图](harness/宋PLUS_DMi_23款_8针_黑熊完整接线图_实验版.png) |
| **B 类：白色 TE TH/.025** | **秦 PLUS DM-i（2021款）**（`BYD-5`） | 12 针（`TE 1318774-1` / `1565894-1`），`23↔25` | 已验证基线（0 焊点直压） | [指南](harness/plus_dm_i_openpilot.md) · [接线图](harness/秦PLUS_DMi_黑熊完整接线图_最终版.png) |
| **B 类：白色 TE TH/.025** | **唐（21–23）/ 宋 Pro（22–24）**（`BYD-6`） | 16 针（`TE 1318386-1` / `1473410-1`），`3↔5` | 实验版草稿（双 CAN1 方案） | [指南](harness/tang_songpro_16pin_openpilot.md) · [接线图](harness/唐_宋Pro_16针_黑熊完整接线图_实验版.png) |
| **C 类：黑/灰 12 针 MQS** | **待实车归属车型**（`BYD-3`） | 12 针 MQS（`8E0972112A`），`23↔25` | 登记待核实 | [开发规范](harness/HARNESS_DEV_DOC.md) |

> 上车通电前务必拔开原车插头实测车身与摄像头侧终端电阻（`3↔5` 与 `23↔25` 二选一），并严格执行指南中的万用表 3 步必测。

---

## 七、目录结构与离线自检

- `opendbc/car/byd/`：A/B/C 三平台控车逻辑与 17 款去重唯一车型配置
- `opendbc/dbc/`：3 份主协议族 DBC（`byd_qzj05.dbc`、`byd_generic_pt.dbc`、官方 `byd_atto3.dbc`）+ 1 份老款雷达 DBC（`byd_tangdm_radar.dbc`）+ 2 份 CAN-FD 雷达 DBC（`byd_radar_fd.dbc`、`byd_radar_seal6_fd.dbc`，由 `opendbc/dbc/generator/byd/byd_radar_fd.py` 生成）及模块化生成器 `opendbc/dbc/generator/byd/`
- `docs/KOMMU_REFERENCE_BACKLOG.md`：相对 `kommuai/opendbc` 的交叉参考清单、待实车核验项与安全红线说明
- `opendbc/safety/modes/byd.h` & `opendbc/safety/tests/`：Panda 安全层与真实 C 编译单元测试
- `harness/`：硬件无损线束制作指南、`3200×1860` 高清接线图、开发规范与单源校验渲染脚本
- `tests/` & `.github/workflows/ci.yml`：9 项离线与 CI 自动校验（仅代表离线仿真通过，**不代表实车可用**）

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

## 八、开源协议与欢迎共建

本仓库采用 [MIT License](LICENSE) 开源。欢迎查看 [CONTRIBUTING.md](CONTRIBUTING.md) 与 [MODELS.md](MODELS.md)，通过 Issue / PR 一起纠错与补充实车验证。
