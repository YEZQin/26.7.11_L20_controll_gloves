# PICO Task 6 本地交付报告

日期：2026-07-18
范围：Task 6（文档、确定性回放、全量验证和审查）；分支仅为
`codex/pico4-ultra-hand-tracking`，起点 `784b02e6a66725eb1f815418c90e979727159fd9`。

## 交付物

- 新增 `data/pico_hand_sample.bin`：由项目的 `encode_pico_packet()` 生成，340 字节，右手 sequence
  `42`，SHA-256 `5a5d2c6c64a9dfb9763b1ebd475445174dfdf3efced066312399c480685cf40f`。
- 新增 `tests/official/test_pico_documentation.py`：读取黄金包并校验编码、SHA、解码后的选中手、直接映射
  q20 与 raw20 11..14 保留槽；同时把操作手册、README 和验证记录的关键安全契约变成回归测试。
- 新增中文 `docs/pico4-ultra-hand-teleop-usage.md`：覆盖 PICO OS 5.13.0+、Hands Only/60 Hz、同一局域网、
  Windows 防火墙、Unity Configure Android Project/Build/ADB 安装、监听/GUI 精确命令、首帧 auto-arm、
  `--no-pico-auto-arm`、150 ms HOLD/DISARM、诊断和故障排查。
- README 将 camera、SpringVR、PICO 作为三种对等且互斥的实时模式保留；旧相机与 SpringVR 指令没有删除。

## TDD 与验证证据

先添加黄金包和文档契约测试，运行
`.\.venv\Scripts\python.exe -m pytest tests\official\test_pico_documentation.py -q`，得到预期 RED：3 failed
（缺少二进制、操作手册以及 README 的 PICO 模式）。随后用编码器生成二进制并补齐文档，GREEN 为
**3 passed in 0.17s**。

后续验证：

- 12 个明确列出的 PICO/CLI/runtime/arbitration/dashboard 文件：**207 passed in 11.61s**；
- 全量 `QT_QPA_PLATFORM=offscreen`：**567 passed in 30.50s**；
- 黄金包单独解码/映射：340 bytes、right、sequence 42、20 q20，保留 11..14 均为 255；
- `python -m l20_official validate --hand both`：左、右均 `ok=true` 且 `hardware_output=false`；
- Unity Task 5 本地既有证据复查：EditMode XML **7/7 passed**，Android batch build log return code 0，APK
  39,787,981 bytes / SHA-256
  `9D66A150169083EFF6401888702C46316F0C5151549027BDF688D67385EBFDC4`。Task 6 不改 Unity，未重复构建。

## 限制与安全边界

所有结果仍是 **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**。本机没有把 APK 安装到 PICO 4 Ultra，
没有在实际头显上确认网络发现、追踪质量、手势方向或佩戴体验；这些是用户必须在同一局域网的真实设备上完成
的物理验收，不能由自动化、APK 存在或离线黄金包替代。Task 6 未合并 main、未推送，也未创建远程分支。

## 独立审查

以 `0407a55`、Task 6 brief、实施计划和设计规格进行的只读审查没有发现 Critical 或 Important 问题。
审查发现报告受本机 `.git/info/exclude` 排除的 Minor 风险；本提交使用强制添加跟踪该报告，确保验证记录中的
相对引用在检出后仍可用。
