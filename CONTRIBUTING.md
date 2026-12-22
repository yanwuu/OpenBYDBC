# 贡献指南（Contributing to OpenBYDBC）

欢迎所有比亚迪车主与 OpenPilot 开发者一起完善 `OpenBYDBC`！在提交 Issue 或 Pull Request 前，请遵守以下几条简单约定：

## 1. 开源红线
- **100% 明文可读**：禁止提交混淆信号名（如 `CID_*`、`sig_*`）、加密载荷或闭源二进制。
- **零联网鉴权与本地文件钩子**：`opendbc/car/byd/` 中严禁出现联网鉴权或 `/data/` 本地文件路径读写。
- **安全白名单最小化**：`opendbc/safety/modes/byd.h` 严禁放行未审查的 TX 报文（例如 `0x3B0` 模拟按键）。
- **不破坏已验证基线**：修改公共逻辑时请确保不破坏 `byd_qzj05.dbc` 秦 PLUS DM-i 回归门禁。

## 2. 提交 PR 前本地运行全部门禁
在仓库根目录执行以下命令，确保全部 **PASS**（与 GitHub Actions CI 完全一致）：

```bash
python3 -m py_compile opendbc/car/byd/*.py
python3 tests/test_qin_regression.py
python3 tests/test_dbc_signals.py
python3 tests/test_fingerprints.py
python3 opendbc/safety/tests/test_byd.py
python3 tests/test_cross_verify.py
cc -Wall -Wextra -Werror -I. -Iopendbc/safety/tests/mock_include \
  opendbc/safety/tests/test_byd_c_harness.c -o /tmp/test_byd_c_harness && /tmp/test_byd_c_harness
```

## 3. 推荐的贡献方向
1. **补齐 `dashcamOnly` 车型指纹**：见 [MODELS.md](MODELS.md) 中标记为 `Needs-Fingerprint` 的车型。
2. **修正 DBC 缩放与偏移**：通过实车 CAN 录包验证 `0x121` 车速、`0x32E` 纵向舒适带符号、`0x342` 踏板与 `0x1E2`/`0x1FC` 转角反馈。
3. **补充真实路测反馈**：在封闭安全场地完成只读/控车验证后，通过 Issue 模板反馈结果。
