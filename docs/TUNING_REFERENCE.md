# OpenBYDBC 调校参数与外部参考核对（2026-12-25）

本文档汇总本地已实车验证的 A 平台基准、B 平台默认保守值，以及外部参考仓库 [er10yi/CPV9-BYD-STE](https://github.com/er10yi/CPV9-BYD-STE)（`CPV9-BYD-STE` 分支，基于 CarrotPilot v9 PC 版）中针对 23 款唐 DM-i 的实车调校数据，供第 3 步同步 `devices/mi9/sunnypilot` 与后续 B 平台实车 `rlog` 标定时查表使用。

> [!IMPORTANT]
> 本仓 `opendbc/car/byd/interface.py` **暂不**引入 `ACTIVE_TANG_DMI_PRESET` 等个人硬编码开关，B 平台在拿到自身实车 `rlog` 峰值前保持保守默认值 `[1.807, 1.674, 0.04]`。

---

## 一、A 平台实测基线（`BYD_QIN_PLUS_DMI_21` / 驱逐舰 05）

| 参数 | 当前值 | 说明 |
| :--- | :--- | :--- |
| 横向模型 | 线性力矩 (`linear`) | 2026-12-21 实车验证基线 |
| `latAccelFactor` | `2.6` | `interface.py` 默认与 `configure_torque_tune` 一致 |
| `friction` | `0.14` | 实车抑制稳态偏航 |
| `latAccelOffset` | `0.0` | 由在线学习补偿 |
| `steeringAngleDeadzoneDeg` | `0.2` | 抑制直道 1.9 Hz 中心猎振 |
| `steerActuatorDelay` | `0.05` | 避免与模型平滑层重复叠加延迟 |
| `longitudinalTuning.kiV` | `0.3` (`kiBP=[0.]`) | SP1 仅保留前馈与 `ki`，`kpV` 已弃用 |

---

## 二、B 平台保守默认值 vs CPV9-BYD-STE（23 唐 DM-i）实测标定

### 1. `torque_data/params.toml`（`[LAT_ACCEL_FACTOR, MAX_LAT_ACCEL_MEASURED, FRICTION]`）

| 来源 / 车型 | `params.toml` 参数 | 状态 |
| :--- | :--- | :--- |
| OpenBYDBC B 平台通用默认 | `[1.0, 2.5, 0.15]` | 保守默认（待各自 `rlog` 标定） |
| CPV9-BYD-STE `BYD_TANG_DMI_23` 实测 | `[1.6, 2.5, 0.17]` | 社区实车参考，待封闭场地复测 |

### 2. 非线性力矩曲线 `sig(lat_accel * a) * b + lat_accel * c` 参考预设

| 预设名 | `[a, b, c]` | 适用场景与手感特点（来自 CPV9-BYD-STE） |
| :--- | :--- | :--- |
| `stock`（本仓现行默认） | `[1.807, 1.674, 0.04]` | 原厂均衡基准，与汉 DM 一致 |
| `linear` / `test`（CPV9 激活） | `[1.65, 1.65, 0.038]` | 降低 `a` 拉长线性区，减小力矩突变，小幅收低 `c` 降蛇行 |
| `comfort` | `[1.70, 1.60, 0.035]` | 柔和舒适，降低弯心冲击与直道修正频率，急弯响应偏慢 |
| `sport` | `[1.807, 1.72, 0.045]` | 增强入弯响应与弯中支撑，高速直道略敏感 |

### 3. `a / b / c` 参数敏感度速查

| 现象 | 优先参数 | 调整方向 |
| :--- | :--- | :--- |
| 入弯车头外推（转向不足） | `c` | `+0.003 ~ +0.005` |
| 入弯扎头过猛（转向过度） | `c` | `-0.003 ~ -0.005` |
| 直道中心发虚 | `c` | `+0.002` |
| 直道频繁蛇行 | `c` | `-0.002` |
| 弯道中段（弯心）外抛 | `b` | `+0.05 ~ +0.10` |
| 弯中方向僵硬、回正晃动 | `b` | `-0.05 ~ -0.10` |
| 手感阶梯感 / 突变感 | `a` | `-0.10 ~ -0.20` |
| 高速变道一把打过来冲击强 | 规划层（非力矩曲线） | 检查 `lateral_planner` / 曲率平滑 |

### 4. CPV9-BYD-STE 其它参考配置（仅作 Sunnypilot 参数调优参考）

- **仪表车速源**：`SpeedFromPCM=1`（CPV9 文档标注唐系列使用 `2` 会显示错误）。
- **弯道偏移**：`AdjustCurveOffset=-25`（实测参考，需按各自摄像头标定与车型确认）。
- **纵向驾驶性格**：`LongitudinalPersonality=3`。
- **不移植项**：CPV9 的 PC 端 USB `webcam_*` 脚本、CH347/JY62 外挂陀螺仪方案面向 x86 小主机，不适用于 AGNOS 20.8 手机平台。
- **补充参考资料**：CPV9 仓库 `helper/比亚迪唐 DMI ／ 汉 DM 横向调校完整指南.pdf`（约 2 MB，按需在线查阅，未拷贝大文件入仓）。

---

## 三、17 款去重车型 `torque_data/params.toml` 对齐表（供第 3 步同步 `xiaomi-sp10`）

| 平台 | `CAR` 标识 | 推荐初始 `params.toml` | 备注 |
| :--- | :--- | :--- | :--- |
| A | `BYD_QIN_PLUS_DMI_21` | `[2.6, 2.5, 0.14]` | 实测基线（与 `interface.py` 一致） |
| B | `BYD_HAN_DM_20` | `[1.0, 2.5, 0.15]` | 通用默认 |
| B | `BYD_HAN_EV_20` | `[1.0, 2.5, 0.15]` | 通用默认 |
| B | `BYD_TANG_DM` | `[1.0, 2.5, 0.15]` | 通用默认 |
| B | `BYD_TANG_DMI` | `[1.0, 2.5, 0.15]` | 实车调试可对照 CPV9 23 唐参考值 `[1.6, 2.5, 0.17]` |
| B | `BYD_TANG_DMP` | `[1.0, 2.5, 0.15]` | 通用默认 |
| B | `BYD_SONG_PLUS_DMI_21` | `[1.0, 2.5, 0.15]` | 通用默认 |
| B | `BYD_SONG_PLUS_DMI_22` | `[1.0, 2.5, 0.15]` | 通用默认 |
| B | `BYD_SONG_PLUS_DMI_23` | `[1.0, 2.5, 0.15]` | 通用默认 |
| B | `BYD_SONG_PRO_DMI` | `[1.0, 2.5, 0.15]` | 通用默认 |
| B | `BYD_YUAN_PLUS_EV` | `[1.0, 2.5, 0.15]` | 通用默认 |
| C | `BYD_SEAL_23` | `[1.0, 2.5, 0.15]` | 转角控制占位，待实车标定 |
| C | `BYD_SEAL_06_DMI` | `[1.0, 2.5, 0.15]` | 转角控制占位，待实车标定 |
| C | `BYD_QIN_L_DMI` | `[1.0, 2.5, 0.15]` | 转角控制占位，待实车标定 |
| C | `BYD_FRIGATE_07_DMI` | `[1.0, 2.5, 0.15]` | 转角控制占位，待实车标定 |
| C | `BYD_TENGSHI_D9_22` | `[1.0, 2.5, 0.15]` | 转角控制占位，待实车标定 |
| C | `BYD_TENGSHI_D9_24` | `[1.0, 2.5, 0.15]` | 转角控制占位，待实车标定 |

---

## 四、为何严禁照搬 CPV9-BYD-STE 的安全层与底层控车代码

对比审查确认 CPV9-BYD-STE 的 `opendbc/safety/safety/safety_byd.h` 及控车文件存在以下高危缺陷，本项目一律拒绝合入：

1. **安全拦截被绕过**：`byd_tx_hook` 在 `steer_torque_cmd_checks` 与 `steer_angle_cmd_checks` 返回失败时仍置 `tx = true`，相当于完全失效。
2. **协议解析错位**：`byd_rx_hook` 将 `0x318`（B 平台力矩）与 `0x1FC`（C 平台转角）的转角/力矩解析逻辑写反。
3. **无条件拦截 `0x32E`**：`byd_fwd_hook` 未判断 `byd_longitudinal_control` 开关即屏蔽原车纵向报文。
4. **缺少 A/C 平台支持**：无秦系 `0xEA/0xEB`（错误归入 B 平台）及海豹/新 e3.0 `0x1E2/0x1FC` 转角实现。
5. **保留旧版控车缺陷**：包括快速接近 1.2x 制动增益被覆盖、`acc_cmd` 未传递增计数器、踏板整数截断死区、转向限幅误用 `aEgo` 与带符号赋值等。
