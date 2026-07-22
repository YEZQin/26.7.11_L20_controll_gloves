# 26.7.11_L20_controll_gloves

[![Python](https://img.shields.io/badge/Python-3.10--3.12-3776AB.svg)](https://www.python.org/)
[![Platform](https://img.shields.io/badge/Platform-Windows-0078D4.svg)](#环境要求)
[![License](https://img.shields.io/badge/Code-Apache--2.0-green.svg)](LICENSE)

LinkerHand L20 MuJoCo 手部遥操作平台。一个项目同时支持：

- SpringVR/Miiglove 数据手套实时遥操；
- 普通电脑相机 + MediaPipe 手势关键点实时遥操；
- PICO 4 Ultra 自带手势识别实时遥操；
- 左右手 L20 官方 URDF/MJCF/STL 模型、状态反馈、看门狗、急停与回放验证。

仓库地址：<https://github.com/YEZQin/26.7.11_L20_controll_gloves>

> [!IMPORTANT]
> **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**
> 当前项目只驱动 MuJoCo 仿真模型，不包含 CAN、RS485、EtherCAT 或实体 L20
> 输出开关。数据异常、跟踪丢失或超时会进入保持/解除武装，不能把本项目当作实体
> 机械手安全控制器使用。

## 三种实时输入模式

| 模式 | 启动参数 | 输入数据 | 主要用途 |
|---|---|---|---|
| 数据手套 | `--input springvr` | Miiglove SDK UDP、48 个骨骼四元数 | 高帧率手指弯曲、侧摆和拇指对掌遥操 |
| 相机手势 | `--input camera` | OpenCV 图像、MediaPipe 21 点手部骨骼 | 无需手套的视觉手势遥操 |
| PICO 头显手势 | `--input pico` | PICO 4 Ultra Unity XR Hands、UDP 26 关节位置 | 无需 PC 摄像头/WSL/手套的头显手势遥操 |

三个模式使用同一套 L20 模型、关节映射、仲裁器、150 ms 看门狗、急停逻辑和
MuJoCo 后端。它们是互斥模式：启动时只选择一个实时输入源，不能让相机、SpringVR 手套和
PICO 头显同时占用控制权；`--input pico` 不启动摄像头、MediaPipe/WSL、Miiglove 或 SpringVR。

当前相机低延迟实现和数据手套快速映射都已位于 `main` 的统一代码中；PICO 接入保存在
`codex/pico4-ultra-hand-tracking` 功能分支。PICO 4 Ultra 的头显配置、构建、安装、诊断和实机验收边界见
[PICO 4 Ultra 手势遥操操作手册](docs/pico4-ultra-hand-teleop-usage.md)。

## 统一数据流与安全边界

数据手套链路：

```text
SpringVR 手套
  -> SpringVR USB 接收器
  -> Miiglove（读取 USB、完成厂商姿态解算）
  -> SDK UDP 7652（1093 字节帧、48 个 x/y/z/w 四元数）
  -> 协议/计数器/手别/四元数/完整性校验
  -> 快速张开同步 + 可选拇指对掌确认
  -> L20 q16 -> 安全仲裁 -> MuJoCo
```

相机链路：

```text
电脑相机或样例视频
  -> Windows OpenCV
  -> MediaPipe 21 个手部关键点
  -> 掌局部/MANO 几何
  -> WSL2 dex-retargeting + Pinocchio
  -> L20 q16 -> 安全仲裁 -> MuJoCo
```

PICO 头显链路：

```text
PICO 4 Ultra 手部追踪
  -> PICO OpenXR + Unity XR Hands（左右各 26 关节，最高 60 Hz）
  -> Android PicoHandUdpBridge（发现/UDP 340 字节帧）
  -> Windows PicoUdpReceiver + 直接几何映射
  -> L20 q16 -> 安全仲裁 -> MuJoCo
```

## 环境要求

基础环境：

- Windows 10/11 64 位；
- Python 3.10、3.11 或 3.12，推荐 Python 3.12；
- Git、PowerShell 和可用的 OpenGL 显示环境；
- 相机模式额外需要 WSL2 与 Ubuntu 22.04；
- 数据手套模式需要 SpringVR 手套、USB 接收器及可用的 libusb-win32 驱动。
- PICO 模式需要 PICO 4 Ultra（PICO OS 5.13.0+）、同一局域网、Hands Only/60 Hz、UDP 15030
  入站防火墙规则，以及用于安装桥接 APK 的 Android Platform Tools；不需要 PC 摄像头、WSL 或手套。

主要固定依赖包括 MuJoCo 3.10.0、NumPy 2.5.1、PyQt5 5.15.11、PyBullet
3.2.7、MediaPipe 0.10.35、OpenCV 4.13.0.92 和 pytest 8.4.1。

## 克隆与基础安装

```powershell
git clone --branch codex/pico4-ultra-hand-tracking --single-branch https://github.com/YEZQin/26.7.11_L20_controll_gloves.git
cd 26.7.11_L20_controll_gloves

$Python312 = py -3.12 -c "import sys; print(sys.executable)"
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1 -PythonPath $Python312
```

验证左右手模型、官方映射和硬件禁用边界：

```powershell
.\.venv\Scripts\python.exe -m l20_official validate --hand both
```

左右手都应显示类似：

```text
ok=true mapping=sdk_urdf urdf_revolute=21 mimic=5 meshes=27 hardware_output=false
```

## 方式一：数据手套遥操

### 1. 仓库内已经包含什么

完整厂商包位于 `Spring_SDK/`，共 66 个文件，包括：

- `Spring_SDK\Miiglove.2022.11.10\Miiglove\Miiglove.2022.11.10.exe`；
- `SpringVR_Comm.dll`、`libusb0.dll` 和 USB 驱动；
- `SpringVR_SDK_20221116_Unity2021.3.13.unitypackage`；
- 厂商客户端运行文件、配置、历史日志和 SDK 说明。

程序默认自动定位仓库内 `Spring_SDK`，一般不再需要填写
`--springvr-sdk-root`。只有使用其他版本 SDK 时才显式传入该参数，或设置环境变量
`SPRINGVR_SDK_ROOT`。

### 2. USB 驱动与 Miiglove

插入接收器后，在设备管理器中应看到 `VID_7651&PID_7651`，状态为正常。不要在
驱动已经正常时反复覆盖安装旧驱动。其他电脑首次安装时，可使用：

```text
Spring_SDK\Miiglove.2022.11.10\Miiglove\User\Drivers\SpringVR-USB-Driver.exe
```

Miiglove 必须负责读取 USB。本项目不会初始化或独占接收器，只消费 Miiglove 发出
的 SDK UDP 数据。Miiglove 中请开启 SDK UDP，目标设为本机，端口与项目保持
`7652`，坐标系推荐选择 `local`。

### 3. 一键启动 Miiglove 并检查 UDP

只读检查，不启动客户端：

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-check `
  --host 0.0.0.0 --port 7652
```

校验 SDK 和 USB 后启动或复用 Miiglove：

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-check `
  --host 0.0.0.0 --port 7652 --launch
```

也可在主控制站“数据手套”页点击“启动并检查 Miiglove”。平台依次反馈 SDK、
USB、驱动、Miiglove 进程、UDP 绑定、协议帧、映射和关节数据完整性。

### 4. 启动 L20 数据手套遥操

左手：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui `
  --hand left --input springvr --springvr-retarget direct `
  --viewer --dashboard --real-time --frames 0
```

右手：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui `
  --hand right --input springvr --springvr-retarget direct `
  --viewer --dashboard --real-time --frames 0
```

推荐操作顺序：

1. 佩戴手套、插入接收器并启动 GUI；
2. 点击“启动并检查 Miiglove”，确认完整性项目通过；
3. 五指完全张开，执行“快速张开同步（约 1 秒）”；
4. 若拇指展开或对掌方向不准，保持四指张开，将拇指移向掌心/小指根部，执行
   “拇指对掌确认（约 2 秒）”；
5. 在独立安全控制窗点击 `ARM / 武装`；
6. 观察目标/实际 q16、最大追踪误差、FPS、帧龄与丢帧数。

完整的直接重定位说明见
[SpringVR 数据手套操作手册](docs/springvr-direct-retarget-usage.md)。

### 5. 单独监听真实 SDK 帧

同一时刻只能有一个程序绑定 UDP 7652。先关闭 L20 GUI，再运行：

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-listen `
  --host 0.0.0.0 --port 7652 --count 100 --timeout 1.0
```

只有计数器持续递增、有效帧增加且 FPS 非零，才表示 Miiglove 正在发包。

## 方式二：相机手势遥操

### 1. 安装相机与 WSL 依赖

首次使用时，在仓库根目录依次完成 Python 3.12 基础环境、Windows 相机依赖和 WSL
优化器安装。已有 `.venv` 也可以重复运行基础安装脚本进行修复：

```powershell
$Python312 = py -3.12 -c "import sys; print(sys.executable)"
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1 -PythonPath $Python312
powershell -ExecutionPolicy Bypass -File scripts\setup_camera_wsl.ps1
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both
```

相机脚本会安装 Windows MediaPipe/OpenCV、下载并校验官方手部模型、检出固定版本的
dex-retargeting，并在 WSL Ubuntu 22.04 中安装 Pinocchio/优化器环境。首次安装
下载量较大，通常需要较长时间。

正常结果应同时确认 `camera=true`、`mediapipe=true`、`wsl=true` 和
`q16=16`。这条命令验证软件环境，不等于已经目视确认真实相机动作。

### 2. 启动真实相机遥操

默认摄像头控制右手：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui `
  --hand right --input camera --camera 0 `
  --viewer --dashboard --real-time --frames 0
```

第二个摄像头控制左手：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui `
  --hand left --input camera --camera 1 `
  --viewer --dashboard --real-time --frames 0
```

启动后会显示 MuJoCo 模型、主控制站和独立相机骨骼窗口。画面按自拍方式镜像；
`WRONG_HAND` 表示识别到的左右手与 `--hand` 不一致。WSL 优化器首次冷启动可能
需要 20–30 秒，此时相机画面仍应继续显示。

相机模式默认在第一帧有效优化结果到达后自动武装。如需手动确认后再控制，可添加
`--no-camera-auto-arm`。

#### 启动状态：为什么一开始是 DISARMED 或 HOLD

这是安全仲裁器在阻止无效数据驱动模型，不是“张开手校准”，也不是模型卡死：

| 状态 | 含义 | 需要做什么 |
|---|---|---|
| `DISARMED` | 正常启动安全状态；正在等待相机、与 `--hand` 一致的手、MediaPipe 21 点、`WSL READY` 和首个有效 `q16` 命令 | 将整只手放入画面，确认手别正确，并等待冷启动完成 |
| `TRACKING` + `WSL READY` | 关键点和优化器已经可用 | 默认模式会在首个有效优化结果到达时自动 ARM；使用 `--no-camera-auto-arm` 时需手动按 `ARM` |
| `ARMED` | 有效手势正在驱动 MuJoCo L20 | 可以正常遥操；界面仍保持 `HARDWARE OUTPUT DISABLED` |
| `HOLD` | 已武装后超过 150 ms 没有有效命令，或发生跟踪丢失、错误手别、优化器异常、用户主动保持；系统冻结最后一个安全姿态 | 先恢复 `TRACKING`、`WSL READY` 和正确手别，再按 `继续`/`ARM` |

默认自动武装只发生在本次启动的第一帧有效优化结果上。进入 `HOLD`、`DISARMED`、
急停或复位后，系统不会在无人确认时反复自动恢复；这时应检查顶部状态，再按
`继续`/`ARM`。若状态仍不变化，关闭占用摄像头的会议软件或浏览器页面，然后重新运行
相机命令。相机遥操只驱动仿真，CAN/ROS2 真机输出仍为禁用状态。

### 3. 用样例视频验证整条相机链

安装脚本完成后，可用 dex-retargeting 官方样例视频做无摄像头验收：

```powershell
.\.venv\Scripts\python.exe -m l20_official camera-smoke `
  --hand left `
  --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" `
  --frames 120
```

成功时应返回退出码 0，并报告 `landmark_frames>0`、`command_frames>0` 和
`moved=true`。详细原理和排障见
[相机手势遥操操作手册](docs/camera-dex-retargeting-usage.md)。

## 方式三：PICO 4 Ultra 头显手势遥操

首次使用时，用 Unity 2022.3 LTS 打开 `pico_unity_bridge/`，依次运行菜单
`L20 PICO/Configure Android Project` 和 `L20 PICO/Build Android Development`，然后安装并启动 APK：

```powershell
adb install -r .\pico_unity_bridge\Builds\L20PicoBridge-development.apk
adb shell monkey -p com.yezqin.l20picobridge 1
```

头显和电脑接入同一局域网后，头显端保持桥接应用打开并在前台运行；电脑端任选一只手启动：

```powershell
# 右手
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input pico --pico-host 0.0.0.0 --pico-port 15030 --viewer --dashboard --real-time --frames 0

# 左手
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input pico --pico-host 0.0.0.0 --pico-port 15030 --viewer --dashboard --real-time --frames 0
```

APK 安装一次即可；每次遥操时必须启动并保持头显桥接应用在前台。完整的 Unity 配置、UDP 防火墙、
`pico-listen` 诊断和安全状态说明见
[PICO 4 Ultra 手势遥操操作手册](docs/pico4-ultra-hand-teleop-usage.md)。

## 界面反馈与安全控制

数据手套窗口重点显示：

- 真实 FPS、最新帧帧龄、总帧、有效/拒绝/丢失/乱序帧；
- 48 个四元数的 `x/y/z/w`、模长与状态；
- 手指弯曲/侧摆、L20 16 路目标 q16、实际 q16 与最大误差；
- SDK、USB、Miiglove、UDP、协议、映射和关节数据完整性。

相机窗口重点显示：

- 原始相机画面、21 点骨骼、识别手别和置信度；
- `TRACKING / WRONG_HAND / LOST / FATAL`；
- WSL 优化器状态、关键点帧数、命令帧数和 L20 q16。

独立安全控制窗提供 `ARM`、`HOLD`、`继续`、`DISARM`、`急停` 和“复位急停”。
急停具有最高优先级；复位急停不会自动重新武装。连续 150 ms 无有效数据时，平台
会自动保持并解除武装，数据恢复后仍需按当前模式的安全策略重新武装。

## 无硬件自动复现

没有手套时可运行仓库内数据回放：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui `
  --hand right --input replay --replay-path data\glove_sample.jsonl `
  --tactile replay --tactile-replay-path data\tactile_sample.jsonl `
  --viewer --dashboard --real-time --frames 600
```

查看官方静态动作：

```powershell
.\.venv\Scripts\python.exe -m l20_sim run --hand right --preset 张开
.\.venv\Scripts\python.exe -m l20_sim list-presets
```

相机模式的无摄像头自动验证使用上一节的 `camera-smoke` 样例视频。

## 常见问题

| 现象 | 处理 |
|---|---|
| `sdk_ok=false` | 确认克隆完整且 `Spring_SDK/` 存在；不要只复制 Python 源码 |
| `usb_ok=false` | 检查 `VID_7651&PID_7651` 是否为当前在线设备；历史幽灵设备不算连接 |
| Miiglove 有手套、L20 FPS 为 0 | 在 Miiglove 开启 SDK UDP，核对本机 IP、端口 7652 和防火墙 |
| UDP 端口占用 | 关闭另一个 GUI、`springvr-listen` 或调试接收器，同一端口只保留一个监听者 |
| 四指正常、拇指不展开 | 五指张开后执行“快速张开同步”，再按需执行“拇指对掌确认” |
| 相机打不开 | 检查 `--camera 0/1`、摄像头权限和是否被会议软件占用 |
| 相机画面有手但模型不动 | 查看手别、`TRACKING`、WSL READY 和命令帧数；先运行 `camera-validate` |
| WSL 长时间未就绪 | 确认 Ubuntu 22.04 可启动，并重新运行 `scripts\setup_camera_wsl.ps1` |
| 模型响应后停止 | 检查看门狗、HOLD、急停锁存和数据帧龄；恢复后按安全策略重新武装 |

## 开发验证

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
git diff --check
```

测试证据和硬件/软件验收边界见 [验证记录](docs/verification.md)。

## 项目结构与第三方许可

```text
Spring_SDK/                Miiglove、USB 驱动、DLL 与 Unity SDK 厂商包
assets/l20/                左右手 L20 官方 URDF、MJCF、STL
config/                    L20 映射、相机和 SpringVR 配置
data/                      可提交的手套、相机关键点、触觉和动作样例
docs/                      相机/手套操作手册、设计与验证记录
scripts/                   Windows 基础安装和相机 WSL 安装脚本
src/l20_official/          统一遥操运行时、输入适配器、GUI 与安全控制
src/l20_sim/               MuJoCo/PyBullet 仿真基础平台
tests/                     自动化测试
```

- 项目自研代码使用 [Apache-2.0](LICENSE)；
- L20 协议与映射来自
  [linkerhand-ros2-sdk](https://github.com/linker-bot/linkerhand-ros2-sdk)；
- L20 模型来自 [linkerhand-sim](https://github.com/linker-bot/linkerhand-sim)；
- dex-retargeting 由相机安装脚本固定版本检出，不直接复制到主源码树；
- `Spring_SDK/` 是用户要求一并发布的第三方厂商包。随包只发现 libusb-win32
  安装器许可证，未发现覆盖全部 SpringVR/Miiglove 二进制的完整再分发许可证；
  项目的 Apache-2.0 不自动覆盖该目录，使用和再分发前请自行确认厂商授权。

## 本机常用命令

以下命令按当前开发电脑路径整理，可逐段复制到 PowerShell：

> 一次只运行一个 `--input` 实时控制命令。相机、数据手套和 PICO 是三选一，切换方式前先关闭当前 GUI。

```powershell
# 进入项目
cd D:\yezq\26.7.11_L20_controll

# 首次基础安装或修复 Python 3.12 环境
$Python312 = py -3.12 -c "import sys; print(sys.executable)"
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1 -PythonPath $Python312

# 验证左右手 L20 模型和硬件禁用边界
.\.venv\Scripts\python.exe -m l20_official validate --hand both

# 数据手套：打开仓库内 Miiglove
& '.\Spring_SDK\Miiglove.2022.11.10\Miiglove\Miiglove.2022.11.10.exe'

# 数据手套：一键检查/启动 Miiglove 和 UDP
.\.venv\Scripts\python.exe -m l20_official springvr-check --host 0.0.0.0 --port 7652 --launch

# 数据手套：左手 L20
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input springvr --springvr-retarget direct --viewer --dashboard --real-time --frames 0

# 数据手套：右手 L20
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input springvr --springvr-retarget direct --viewer --dashboard --real-time --frames 0

# 数据手套：单独接收 100 帧（运行前关闭占用 7652 的 L20 GUI）
.\.venv\Scripts\python.exe -m l20_official springvr-listen --host 0.0.0.0 --port 7652 --count 100 --timeout 1.0

# 相机：首次安装 Windows/WSL 相机链（先执行上面的基础安装）
powershell -ExecutionPolicy Bypass -File scripts\setup_camera_wsl.ps1

# 相机：验证左右手依赖和优化器
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both

# 相机：默认摄像头控制右手
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input camera --camera 0 --viewer --dashboard --real-time --frames 0

# 相机：第二个摄像头控制左手
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input camera --camera 1 --viewer --dashboard --real-time --frames 0

# PICO：安装本机已经构建好的开发 APK（首次安装或 APK 更新后执行）
adb install -r .\pico_unity_bridge\Builds\L20PicoBridge-development.apk

# PICO：启动头显桥接应用；启动后在头显端保持桥接应用打开并在前台运行
adb shell monkey -p com.yezqin.l20picobridge 1

# PICO：右手 L20
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input pico --pico-host 0.0.0.0 --pico-port 15030 --viewer --dashboard --real-time --frames 0

# PICO：左手 L20
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input pico --pico-host 0.0.0.0 --pico-port 15030 --viewer --dashboard --real-time --frames 0

# 无手套/无相机：样例回放
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input replay --replay-path data\glove_sample.jsonl --tactile replay --tactile-replay-path data\tactile_sample.jsonl --viewer --dashboard --real-time --frames 600

# 完整测试
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest -q

# 查看所有入口和 GUI 参数
.\.venv\Scripts\python.exe -m l20_official --help
.\.venv\Scripts\python.exe -m l20_official gui --help
```
