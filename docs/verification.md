# L20 MuJoCo 平台验证记录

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

`springvr-check` 默认是只读检查；只有显式 `springvr-check --launch` 才可能启动真实 Miiglove，因此未执行该启动形式。`springvr-listen` 也未绑定真实 UDP 端口。当前交付只能依据注入式 socket/进程检查、构造帧和自动测试确认协议与软件链路。USB 接收器、在线帧、真实动作、断流 150 ms 和恢复不自动 ARM 必须按手册在硬件接入后验证；未观察到有效在线帧不得声称硬件验收通过。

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
