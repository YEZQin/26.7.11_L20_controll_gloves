# L20 MuJoCo 平台验证记录

## 2026-07-22 PICO 4 Ultra 手势遥操：软件与操作者实机验收

本次变更由 `codex/pico4-ultra-hand-tracking` 功能分支通过 GitHub PR 合入 `main`，保留完整提交历史，
并保持 **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**。PICO 输入与 camera、SpringVR 是互斥模式，
仅 PICO 模式绑定 UDP `15030`，不会启动 PC 摄像头、MediaPipe/WSL、Miiglove 或 SpringVR。

黄金包 `data/pico_hand_sample.bin` 由 Python `encode_pico_packet()` 生成：固定 340 字节、右手、
sequence `42`、26 个关节全掩码。SHA-256：

```text
5a5d2c6c64a9dfb9763b1ebd475445174dfdf3efced066312399c480685cf40f
```

专门的 `tests/official/test_pico_documentation.py` 解码此文件，核对 SHA、选中手、映射 q20 和
保留 raw20 槽 `11..14=255`，并把 README/操作手册的 PICO 安全契约作为文档回归测试。完整操作流程见
[PICO 4 Ultra 手势遥操操作手册](pico4-ultra-hand-teleop-usage.md)，包括 PICO OS 5.13.0+、
Hands Only/60 Hz、同一局域网和 Windows 防火墙、Unity Android 构建/ADB 安装、首帧 auto-arm、
`--no-pico-auto-arm`、150 ms HOLD/DISARM 与 `hardware_output=false`。

2026-07-22，操作者完成 PICO 4 Ultra APK 安装、桥接应用运行和真实佩戴手势到 MuJoCo 的端到端验收，
反馈为“PICO 能够比较完美地控制 L20 仿真模型”。该物理验收补充了下面的软件证据，但只覆盖仿真链路；
不代表实体 L20 硬件输出已经启用或通过验收，`hardware_output=false` 边界保持不变。

本次最终软件验证记录：

- PICO 协议、接收器、健康、映射、运行时、Unity 静态契约、文档契约、CLI、仲裁器和 Dashboard 组合：
  **207 passed in 11.61s**；
- 合并前全项目回归（`QT_QPA_PLATFORM=offscreen`）：**569 passed in 27.73s**；
- 黄金包单独解码/映射：`golden_ok=true bytes=340 hand=right sequence=42 mapped_q20=20`
  且保留槽为 `(255.0, 255.0, 255.0, 255.0)`；
- `validate --hand both`：左右手均为 `ok=true`、`mapping=sdk_urdf`、`hardware_output=false`；
- 沿用并重新本地检查的 Task 5 Unity 证据：EditMode XML 为 **7/7 passed**，Android batch build log
  以 return code 0 结束，APK `Builds/L20PicoBridge-development.apk` 为 39,787,981 字节、SHA-256
  `9D66A150169083EFF6401888702C46316F0C5151549027BDF688D67385EBFDC4`。Task 6 没有修改 Unity，
  因此没有重复构建。

运行记录、检查命令和限制见 `.superpowers/sdd/pico-task-6-report.md`。

## 2026-07-16 SpringVR 低延迟、拇指展开与独立安全窗

基线可用版本继续保存在 `codex/springvr-direct-retarget`；本次改进位于 `codex/springvr-fast-thumb-safety-panel`。Miiglove 仍是唯一 USB 读取者，L20 只消费 SDK UDP，平台仍为 **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**。

本次软件验收结果：

- 变更相关专项：144 项全部通过；
- 全项目：443 项全部通过；
- `validate --hand both`：左右手均为 `ok=true`、`mapping=sdk_urdf`、`hardware_output=false`；
- `git diff --check`：无空白错误；
- SpringVR 命令斜率由 600 提高为 6000 raw/s，0–255 完整行程为 22 个 2 ms 控制步（约 44 ms）；
- 实际标准无接触阶跃复测选择 `kp=20、damping=0.7`，代表关节 T90 最大 66 ms、最大过冲约 3.5%，均满足 T90 小于 80 ms 和过冲小于 5%；
- 实时循环改为墙钟增量和截止时间调度，计算时间不再叠加固定 2 ms 休眠；暂停恢复后的平滑增量封顶 20 ms；
- 张开同步后 16 路等于官方“张开”预设，左右手 `thumb_joint0` 都约为 `-0.297 rad`；拇指对掌确认、跨度不足原子保留、陈旧流/设备/坐标变化取消均有自动化覆盖；
- 独立安全窗的六个事件、共享 ARM 准入、默认置顶、隐藏/重开、主窗联动关闭、最大 q16 误差均通过 Qt offscreen 测试。

现场一键自检命令：

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-check `
  --sdk-root 'D:\yezq\Spring_SDK' --host 0.0.0.0 --port 7652 --launch
```

本次执行得到 SDK 指纹 `0CA3315F9499FFD3811128F0D3B3076E4EACFC559C28BBC8024DB9D26E78418F`，SDK 校验和 UDP 绑定通过，但 Windows 当前把 `USB\VID_7651&PID_7651\20873299324D` 标为 `CM_PROB_PHANTOM`，`pnputil /enum-devices /connected` 也没有发现在线实例，`libusb0` 为 `Stopped/Manual`。启动器因此按安全规则未启动 Miiglove，100 帧 UDP 现场复验不能在该硬件状态下执行。这个结果与本线程稍早捕获到的真实 `device=1/local` 连续 500 帧不同，说明接收器在最终验收时已从 Windows 当前会话离线；不把软件回归冒充为本次真实拇指动作验收。

可视化检查实际启动了主数据窗口和独立安全窗口；Windows 随后弹出 Python 网络防火墙许可框。验收没有放行或修改防火墙，测试进程已全部关闭。界面结构、按钮动作和关闭行为以 23 项 Qt 自动化结果为准。

## 2026-07-16 SpringVR SDK 免校准直映射

操作说明见 [SpringVR SDK 免校准直映射操作手册](springvr-direct-retarget-usage.md)。新分支 `codex/springvr-direct-retarget` 默认使用 `--springvr-retarget direct`，Miiglove 仍负责 USB 与厂商姿态解算；L20 直接消费 SDK UDP 7652 的 48 个局部四元数，不要求三动作初始化。旧的 `calibrated` 模式和原分支均保留。

本次软件验证结果：

- `pytest -q`：420 项全部通过；
- SpringVR 直映射、运行时、启动器和 Qt 专项组合：104 项全部通过；
- `validate --hand both`：左右手均为 `ok=true`、`mapping=sdk_urdf`、`hardware_output=false`；
- `git diff --check`：无空白错误；
- GUI 已以左手、`springvr`、`direct`、SDK 7652 启动，保持未武装，端口由运行时独占监听；
- 五指汇总、16 路关节条、死区/限位、会话张开零位和折叠的 48 四元数高级视图均有 Qt offscreen 自动化覆盖。

当前实机复查与 2026-07-15 的成功验收状态不同：Windows `Get-PnpDevice -PresentOnly` 没有返回 `VID_7651&PID_7651`，设备管理器仅保留 `CM_PROB_PHANTOM` 的历史 SpringVR/libusb 记录，`libusb0` 为 `Stopped/Manual`。在核验通过的 SDK 目录启动 Miiglove 后，进程正常存在，但 `springvr-listen --count 100 --timeout 1.0` 明确超时。无管理员权限的 `pnputil /scan-devices` 返回 Access denied。由此可将本次阻塞定位在 Windows 当前未枚举 USB 接收器，不能归因于 L20 UDP 解析或直映射；在接收器重新在线前，不声称本次已验证真实手指方向或仿真跟随。2026-07-15 已记录的真实 `device=1/local`、连续 100 帧和约 330–400 FPS 证据仍保留在下节，但不冒充本次现场状态。

平台继续保持 **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**。USB/UDP 恢复、重新检查连接或设置会话零位均不会自动 ARM。

## 2026-07-15 SpringVR 数据手套仿真遥操

操作与实机待验收清单见 [SpringVR 数据手套驱动 L20 仿真操作手册](springvr-glove-teleop-usage.md)。本次文档与软件验收使用以下精确命令：

```powershell
.\.venv\Scripts\python.exe -m l20_official --help
.\.venv\Scripts\python.exe -m l20_official springvr-check --help
.\.venv\Scripts\python.exe -m l20_official springvr-listen --help

$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_protocol.py tests\official\test_springvr_health.py tests\official\test_springvr_calibration.py tests\official\test_springvr_launcher.py tests\official\test_springvr_runtime.py tests\official\test_dashboard_qt.py tests\official\test_cli_official.py -q
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
git diff --check
git status --short
```

2026-07-15 实机复验时，Miiglove 已能显示手套关节点，但 PlayerPrefs 中 SDK/MAYA/CUSTOM 三个 UDP 输出均为关闭状态，原 GUI 又默认监听广播端口 7655，因此只出现“本地端口绑定成功”而没有姿态帧。备份用户配置后开启 Miiglove SDK 输出，并把本地端与远程 SDK IP 设置为本机 `192.168.1.4`；Miiglove 重连后在 SDK 端口 7652 收到真实 `device=1`、`coordinate=local` 姿态流。

现场执行 `springvr-listen --count 100 --timeout 1.0`，计数器从 228662 连续增长到 228761，100 帧全部通过且退出码为 0。随后启动左手 L20 GUI，观察到约 330–400 FPS、正数 `age`（约 5–8 ms）、48 个四元数持续刷新，SDK/USB/Miiglove/本地监听/协议帧五项通过。现场同时暴露并修复 Windows `time.monotonic()` 仅 15.625 ms 分辨率导致高速连续帧时间戳相同，以及接收器/看门狗时基不一致导致负 `age` 的问题。张开 → 握拳 → 侧摆校准、骨节活动确认和显式 ARM 必须由佩戴者配合完成；未完成这三步前保持 HOLD，不能声称动作映射验收完成。

实机流速还暴露了校准时基问题：原实现按原始帧数采 30/30/60 帧，在约 400 FPS 下每阶段仅持续约 0.08/0.08/0.15 秒。运行时现将校准样本独立限频为最高约 30 Hz，原始显示和健康监测仍保留全帧率；回归测试证明 400 Hz 输入的前 0.25 秒只采 8 个样本，张开/握拳覆盖约 1 秒，侧摆覆盖约 2 秒，并验证精确 30 Hz 输入不会因浮点舍入漏采、31 Hz 输入不会混叠为约 15.5 Hz。

修复后的 SpringVR 专项测试为 167 项通过；全项目测试为 389 项通过。现场继续活动手套后完整性达到 6/7，仅校准项未完成。

`springvr-check` 默认仍是只读检查；只有显式 `springvr-check --launch` 才可能启动真实 Miiglove。命令行与 GUI 的默认 SpringVR 端口已改为 SDK 模式 7652，CUSTOM/广播仍可显式使用 7654/7655。

平台保持 **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**。`validate --hand both` 的左右手结果必须包含 `hardware_output=false`，SpringVR CLI 正常与错误输出也明确保留此边界。

## 2026-07-12 官方遥操与传感 GUI 增量验证

- 分支：`codex/official-l20-teleop-sensors`；旧 `src/l20_sim` 未修改。
- 全量自动化：154 项（包含原 99 项回归）；最终耗时以本分支最新 `pytest` 输出为准。
- 左右手：21 revolute、5 mimic、27 mesh；映射 `sdk_urdf`；硬件输出 false。
- 左右手 20 槽在原始值 0、127.5、255 下均与 SDK 公式一致。
- 30 Hz 限流、150 ms 看门狗、20 rad/s SpringVR 逐骨节角速度上限、候选帧时间连续性、乱序丢弃、未 ARM 时 RESUME 仍保持、急停/复位均有注入式测试。
- 仿真步进前另以 `600 raw-unit/s` 斜率平滑目标，避免手指接收不连续阶跃造成高速晃动。
- GUI 的 20 滑块、四页签、五热图、五波形、掌心不可用提示、原始轨迹与进程回收均通过 offscreen 测试。
- Windows 已验证 MuJoCo 先于 Qt/OpenGL 延迟加载，避免 DLL 1114 启动失败。

验证日期：2026-07-12
环境：Windows，Python 3.12.13，MuJoCo 3.10.0，PyQt5 5.15.11 / Qt 5.15.2，pyqtgraph 0.14.0，PyBullet 3.2.7。

## 官方资产

- `linker-bot/linkerhand-sim`：`539f03b2a96bd1456db0b5ff2abeee14326207d2`。
- `linker-bot/linkerhand-ros2-sdk`：`5f4f36c660843f7fc26990348d49b402ed9fac48`。
- 左右手分别验证 26 个 URDF joint、21 个 revolute、5 个 mimic、16 个独立自由度、27 个 STL 和 21 个 MuJoCo 位置执行器。
- URDF 和 MJCF 的模型名称、关节名称和上下限已交叉验证。
- 官方 MJCF 保持字节不变；mesh 通过 MuJoCo 内存资产表加载，避免重复保存 STL。

## 根因复现与修正

旧 PyBullet 全自碰撞模式实测最大内部接触力约 `1.03e8 N`，关节速度达到 `100 rad/s`。关闭全自碰撞后静态目标误差降至约 `1.7e-10 rad`。

官方 MJCF 原始接触设置中，`base_link` 与手指安装根部相交，实测内部接触力约 `2.1e7 N`。运行时仅关闭 `base_link` 的内部碰撞掩码后，静态左右手 q16 RMS 误差约 `0.00061 rad`，稳定速度接近零。官方 XML 和 STL 几何没有修改。

同时修正了官方槽位映射，例如槽 10 → `thumb_joint0`、槽 5 → `thumb_joint1`、槽 0 → `thumb_joint2`。

## 自动化测试

命令：

```powershell
.\.venv\Scripts\python.exe -m pytest -q
```

结果：`99 passed in 15.07s`，0 失败。覆盖协议映射、URDF/MJCF 资产、左右手 MuJoCo 稳定性、动态限位、PyBullet 回归、CSV、日志、轨迹窗口队列、CLI 和硬件禁用边界。

## 左右手完整轨迹

命令：

```powershell
.\.venv\Scripts\python.exe -m l20_sim smoke --hand left --csv data\sample_open_fist.csv --frames 2500 --log data\logs\mujoco-left-verification.jsonl
.\.venv\Scripts\python.exe -m l20_sim smoke --hand right --csv data\sample_open_fist.csv --frames 2500 --log data\logs\mujoco-right-verification.jsonl
```

两次运行均完成 2500 帧、5.0000 秒，退出码为 0。最后 250 帧结果：

| 手 | 最大绝对速度 | 最大 q16 RMS 误差 | 全部 settled | 最大软限位容差 |
|---|---:|---:|---|---:|
| 左手 | `1.3686e-05 rad/s` | `0.00060878 rad` | 是 | `0.00080299 rad` |
| 右手 | `1.3686e-05 rad/s` | `0.00061304 rad` | 是 | `0.00086435 rad` |

两侧均低于验收阈值 `0.1 rad/s`、`0.02 rad` 和 MuJoCo 求解器 `0.001 rad` 动态限位容差；所有记录值均为有限数。

## 双窗口 GUI

命令：

```powershell
.\.venv\Scripts\python.exe -m l20_sim run --hand right --csv data\sample_open_fist.csv --frames 600
```

结果：MuJoCo 模型窗口和四组原始数据点线窗口成功启动；运行 600 帧、1.2000 秒后正常退出，退出码为 0；检查未发现遗留的 `l20-trajectory-window` Python 进程。

## 安装脚本与 wheel

`scripts/setup_windows.ps1` 在现有 `.venv` 中重新执行成功，依次完成依赖安装、左右手资产验证和各 120 帧 MuJoCo 冒烟测试，退出码为 0。

构建得到 `l20_sim_platform-0.1.0-py3-none-any.whl`（13,490,237 字节）。检查确认 wheel 同时包含左右手 MJCF、URDF 和 STL。将 wheel 安装到隔离目标目录、把工作目录切换到源码仓库之外后，左右手 `validate` 和右手 60 帧 MuJoCo smoke 均成功，证明正常运行不依赖源码目录。

## 环境边界

- 本阶段未连接 CAN、RS485、ROS2 Topic 或真机。
- 当前主机未安装 WSL Linux 发行版，因此没有声称完成 Linux GUI 实测。

## 2026-07-14 即时 URDF 定向摄像头重定向

本分支从可实时控制的 `e587350` 建立，恢复 dex-retargeting 对官方 q16 全部 16 个
独立关节的即时优化。MediaPipe/MANO 的 10 条人体目标向量先转换为掌局部方向，
再逐条缩放到官方 L20 URDF 可达中性位连杆长度并旋转到 URDF 掌基；不再要求 15/20
开手标定，也不修改官方模型、SDK 槽位或硬件禁用边界。

自动无窗口验收：

```powershell
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand left --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" --frames 120
```

可视化验收（同时弹出 MuJoCo、控制站、视频骨骼窗口）：

```powershell
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand left --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" --frames 600 --show
```

本机真实 WSL 验证：左右手均报告 `q16=16`；600 帧样例得到
`landmark_frames=600`、`command_frames=596`、`moved=true`、
`camera_alive=false`、`hardware_output=false`。固定张开手连续输入 30 次时，左手
非侧摆屈曲最大值始终为 `0.000000 rad`，拇指基座保持官方最小可达值
`0.122000 rad`；镜像右手张开姿态的非侧摆屈曲最大值也是 `0.000000 rad`。
另以 `--show --frames 120` 实际启动可视链路，得到 120 个关键点帧、117 个控制帧、
`moved=true`，三个窗口随有限视频测试正常回收。
## 2026-07-17 相机与数据手套统一发布验证

本次验证确认相机遥操和 SpringVR 数据手套遥操位于同一代码树，并把完整
`Spring_SDK` 纳入仓库。验证环境为 Windows，Python 虚拟环境位于 `.venv`。

SDK 源目录 `D:\yezq\Spring_SDK` 与仓库目录 `Spring_SDK` 的逐文件 SHA-256
比对结果：66 个文件、83,357,363 字节、无缺失、无额外、无内容变化；最大文件
28,969,536 字节，低于 GitHub 100 MiB 单文件限制。四个关键 SDK 文件的项目指纹为：

```text
0CA3315F9499FFD3811128F0D3B3076E4EACFC559C28BBC8024DB9D26E78418F
```

相机与手套重点测试：

```text
85 passed in 3.57s
```

全量测试：

```text
443 passed in 21.19s
```

左右手模型验证：

```text
left:  ok=true mapping=sdk_urdf urdf_revolute=21 mimic=5 meshes=27 hardware_output=false
right: ok=true mapping=sdk_urdf urdf_revolute=21 mimic=5 meshes=27 hardware_output=false
```

相机软件链验证：

```text
left: camera=true mediapipe=true wsl=true q16=16 hardware_output=false
right: camera=true mediapipe=true wsl=true q16=16 hardware_output=false
```

SpringVR 只读检查确认仓库内 SDK 和 UDP 绑定通过：

```text
sdk_ok=true udp_bound=true
sdk_fingerprint=0CA3315F9499FFD3811128F0D3B3076E4EACFC559C28BBC8024DB9D26E78418F
hardware_output=false
```

执行检查时 Windows 返回 `usb_ok=false`、`libusb0=Stopped`、
`miiglove_running=false`，因此本次记录不声称完成了真实手套动作验收。该结果只表示
检查瞬间接收器或驱动服务不在线、Miiglove 未运行，不影响 SDK 文件完整性、UDP
解析、回放测试和自动化测试结论。真实手套验收应在接收器在线且 Miiglove 发出
递增计数器帧时重新执行 `springvr-check --launch` 和 `springvr-listen`。

根 README 的自动检查确认相机与手套启动标记齐全、相对链接全部存在、42 个代码
围栏配对，且最后一个二级标题为“本机常用命令”。

发布前另从当前提交执行一次 `git clone --no-local --single-branch`。首次复现发现 Git
会在 Windows 上规范化三个 SDK 文本文件的行尾，造成克隆内容与厂商源目录不完全
一致；加入 `Spring_SDK/** -text` 并重新按源文件字节规范化 Git blob 后，再次进行
全新克隆。最终结果为 66/66 文件逐项 SHA-256 一致，默认 SDK 根目录指向克隆仓库内
`Spring_SDK`，关键 SDK 指纹校验通过，README 同时包含 `--input camera` 和
`--input springvr`。
## 2026-07-16 低延迟摄像头遥操

本分支只提高既有相机链路的两个带宽参数：左右手 dex-retargeting
`low_pass_alpha` 从 `0.2` 改为 `0.35`，相机专用命令斜率从
`1800 raw-unit/s` 改为 `3000 raw-unit/s`。固定低通达到阶跃 90% 的时间由
30 Hz 下约 366.7 ms 缩短到约 200 ms；完整 255 单位命令过渡由约 141.7 ms
缩短到 85 ms，两个软件阶段合计减少约 223 ms。MuJoCo 执行器、30 Hz 仲裁、
150 ms 看门狗、非相机输入的 `600 raw-unit/s` 和真机禁用边界均未修改。

隔离工作树全量回归结果为 `397 passed in 19.90s`。真实 WSL 左右手均报告
`camera=true mediapipe=true wsl=true q16=16 hardware_output=false`。官方视频
600 帧验收得到 `landmark_frames=600`、`command_frames=595`、`moved=true`、
`camera_alive=false`、`backend=mujoco`、`hardware_output=false`。第三方
MediaPipe 的 XNNPACK、feedback manager 和 NORM_RECT 信息仍属于非致命诊断输出。
