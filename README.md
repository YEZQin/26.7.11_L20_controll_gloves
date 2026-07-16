# 26.7.11_L20_controll_gloves

[![Python](https://img.shields.io/badge/Python-3.10--3.12-3776AB.svg)](https://www.python.org/)
[![Platform](https://img.shields.io/badge/Platform-Windows-0078D4.svg)](#环境要求)
[![License](https://img.shields.io/badge/License-Apache--2.0-green.svg)](LICENSE)

LinkerHand L20 MuJoCo 数据手套遥操平台。项目使用 Miiglove/SpringVR 数据手套的 SDK UDP 姿态流，实时显示 48 个骨骼四元数、帧率、帧龄、丢帧与完整性状态，并将手部姿态重定位到左右 L20 灵巧手仿真模型。

仓库地址：<https://github.com/YEZQin/26.7.11_L20_controll_gloves>

> [!IMPORTANT]
> **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**<br>
> 当前仓库只驱动 MuJoCo 仿真，不包含 CAN、RS485、EtherCAT 或实体 L20 输出开关。Miiglove 负责读取 USB 和厂商姿态解算；L20 程序不初始化、不独占数据手套 USB，只接收 SDK UDP。

## 已实现功能

- 左右 LinkerHand L20 官方 URDF、MJCF、STL 和 SDK 20 槽映射；
- Miiglove 一键启动与 SDK、USB、驱动、UDP 检查；
- SpringVR SDK UDP 7652 协议解析与最新帧消费；
- 真实 FPS、帧龄、有效/拒绝/丢失/乱序帧和 48 个四元数显示；
- SDK 直映射，不要求传统“张开 → 握拳 → 侧摆”三动作初始化；
- 推荐的“快速张开同步（约1秒）”，将整手对齐到官方 L20 张开姿态；
- 可选“拇指对掌确认（约1秒）”，学习当前佩戴状态的拇指对掌方向；
- SpringVR 专用 6000 raw-unit/s 墙钟平滑，完整 0–255 行程约 44 ms；
- MuJoCo SpringVR 动力学 `kp=20`、`damping=0.7`，代表关节 T90 最大约 66 ms、过冲约 3.5%；
- 150 ms 看门狗、显式 ARM、HOLD、DISARM 和急停锁存；
- 独立安全控制窗，可在查看主窗口数据时始终保留控制按钮和关键状态；
- 手套回放、摄像头遥操、触觉仿真、CSV 轨迹和完整自动化测试。

## 数据链路

```text
SpringVR 手套
  → USB 接收器
  → Miiglove（厂商姿态解算）
  → SDK UDP 7652 / 48 个局部骨骼四元数
  → 协议、身份、计数器、四元数与完整性检查
  → 快速张开参考 / 可选拇指对掌轴
  → L20 16 路独立关节 q16
  → ARM / HOLD / E-STOP / 150 ms 看门狗
  → 6000 raw-unit/s 墙钟平滑
  → MuJoCo L20 仿真
  → 实际 q16、最大跟踪误差和独立安全控制窗
```

UDP 接收器会清空 socket 中的旧帧，只使用最新有效帧；Qt 快照队列大小为 1，界面变慢不会向控制链反向积压历史动作。

## 环境要求

### 基础软件

- Windows 10/11 64 位；
- Python 3.10、3.11 或 3.12，暂不支持 Python 3.13；
- Git 和 PowerShell；
- 可正常创建 Python 虚拟环境并安装 PyPI 依赖；
- MuJoCo 可用的 OpenGL 显示环境。

主要固定依赖：MuJoCo 3.10.0、NumPy 2.5.1、PyQt5 5.15.11、pyqtgraph 0.14.0、PyBullet 3.2.7、pytest 8.4.1。

### 数据手套

- SpringVR/Miiglove 数据手套与 USB 接收器；
- 厂商提供的 `Spring_SDK` 文件夹；
- Windows 能正常枚举 `VID_7651&PID_7651`；
- 厂商驱动或 `libusb0` 正常运行；
- Miiglove 的 SDK UDP 输出开启，默认端口为 7652，坐标系推荐 `local`。

厂商 SDK 不随本仓库分发。请合法取得后保存在任意本地目录，并通过 `--springvr-sdk-root` 指定，例如 `D:\yezq\Spring_SDK`。

## 五分钟快速复现

### 1. 克隆

```powershell
git clone https://github.com/YEZQin/26.7.11_L20_controll_gloves.git
cd 26.7.11_L20_controll_gloves
```

### 2. 安装

推荐使用 Python 3.12：

```powershell
$Python312 = py -3.12 -c "import sys; print(sys.executable)"
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1 -PythonPath $Python312
```

安装脚本会创建 `.venv`、安装依赖，并运行左右手模型、仿真和官方映射冒烟检查。若已有 `.venv`，脚本会复用它。

### 3. 验证模型与硬件禁用边界

```powershell
.\.venv\Scripts\python.exe -m l20_official validate --hand both
```

正确结果中左右手都应包含：

```text
ok=true mapping=sdk_urdf urdf_revolute=21 mimic=5 meshes=27 hardware_output=false
```

### 4. 启动左手数据手套遥操

```powershell
.\.venv\Scripts\python.exe -m l20_official gui `
  --hand left `
  --input springvr `
  --springvr-retarget direct `
  --springvr-sdk-root 'D:\path\to\Spring_SDK' `
  --viewer --dashboard --real-time `
  --frames 0
```

右手只需把 `--hand left` 改为 `--hand right`。省略 `--springvr-device-id` 时，程序会用连续 3 帧自动确认设备。

## Miiglove 与 UDP 检查

### GUI 一键检查

进入主控制站“数据手套”页，点击“启动并检查 Miiglove”。平台将按顺序检查：

1. `Spring_SDK` 文件与指纹；
2. USB 接收器；
3. 驱动服务；
4. 已运行或可启动的 Miiglove；
5. 本地 UDP 7652 绑定；
6. 真实姿态协议帧和 48 个四元数。

如果 Miiglove 已运行，平台会复用现有进程，不会重复启动。

### 命令行一键检查

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-check `
  --sdk-root 'D:\path\to\Spring_SDK' `
  --host 0.0.0.0 --port 7652 --launch
```

### 独立接收 100 帧

先关闭占用 7652 的 L20 GUI，保持 Miiglove 运行：

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-listen `
  --host 0.0.0.0 --port 7652 --count 100 --timeout 1.0
```

同一时刻只能有一个程序绑定 7652。“UDP 已绑定”只代表端口可用，必须同时看到计数器递增、有效帧增加和非零 FPS 才代表 Miiglove 正在发包。

## 推荐操作流程

1. 戴好手套并连接 USB 接收器；
2. 启动 L20 SpringVR GUI；
3. 点击“启动并检查 Miiglove”；
4. 确认 SDK、USB、Miiglove、UDP、协议帧、映射和 16 路关节数据全部通过；
5. 五指完全张开并保持稳定，点击“快速张开同步（约1秒）”；
6. 状态变为“会话张开零位”后，检查五指条形图；
7. 如需提高拇指对掌准确度，保持其他四指张开，把拇指移向小指根部或掌心并保持最终姿势；
8. 点击“拇指对掌确认（约1秒）”，保持到状态变为“会话对掌轴”；
9. 在独立安全控制窗点击 `ARM / 武装`；
10. 观察模型动作、帧龄和最大 q16 跟踪误差。

张开同步后，16 路目标以官方 L20“张开”预设为基线，左右手 `thumb_joint0` 均约为 `-0.297 rad`。同步和拇指轴只保存在当前会话，不写用户校准文件；重新启动后恢复默认。

## 独立安全控制窗

主控制站启动时会同时显示“L20 遥操安全控制”窗口，默认置顶。关闭该窗口只会隐藏，可从主窗口“遥操作与诊断”页重新打开。

| 按钮 | 行为 |
|---|---|
| `ARM / 武装` | 七项完整性通过、数据新鲜且未急停时开始遥操 |
| `HOLD / 保持` | 冻结当前模型姿势，不继续跟随手套 |
| `继续` | 仅在仍处于武装且健康时解除保持 |
| `DISARM / 解除武装` | 结束遥操，后续必须再次显式 ARM |
| `急停` | 立即锁存急停并保持，任何状态下优先执行 |
| `复位急停` | 只解除急停锁存，不会自动 ARM 或恢复动作 |

窗口持续显示输入模式、左右手、设备 ID、FPS、帧龄、看门狗、完整性通过数、张开参考、拇指轴来源和目标/实际 q16 最大绝对误差。急停锁存期间两个窗口的 ARM 都会禁用，运行时也会忽略 ARM 请求。

## 主窗口反馈

| 显示 | 含义 |
|---|---|
| FPS / age | SDK 有效帧率和最后有效帧年龄 |
| 总帧 / 有效 / 拒绝 | 接收和协议校验结果 |
| 丢帧 / 乱序 | 厂商计数器间隙或倒退 |
| 48 四元数 | Miiglove 提供的局部骨骼方向及模长 |
| 五指弯曲 / 侧摆 | 当前直映射摘要 |
| 16 路关节条 | L20 q16 归一化值、死区和限位 |
| target / actual q16 | 目标关节与 MuJoCo 实际位置 |
| 最大跟踪误差 | 16 路目标与实际位置的最大绝对差 |
| 完整性 | SDK、USB、Miiglove、UDP、协议、映射和关节数据准入 |

连续 150 ms 没有有效帧时，看门狗自动 HOLD 并 DISARM。数据恢复后不会自动重新武装。

## 没有数据手套时演示

可使用仓库内样例回放验证 GUI、模型、轨迹和安全边界：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui `
  --hand right `
  --input replay --replay-path data\glove_sample.jsonl `
  --tactile replay --tactile-replay-path data\tactile_sample.jsonl `
  --viewer --dashboard --real-time `
  --frames 600
```

也可查看官方静态动作：

```powershell
.\.venv\Scripts\python.exe -m l20_sim run --hand right --preset 张开
.\.venv\Scripts\python.exe -m l20_sim list-presets
```

## 常见问题

| 问题 | 检查与处理 |
|---|---|
| `usb_ok=false` | 在设备管理器确认 `VID_7651&PID_7651` 当前在线；`CM_PROB_PHANTOM` 表示只有历史实例，需重新插接接收器 |
| `libusb0=Stopped` | 先确认接收器在线，再检查厂商驱动安装和服务状态；无设备时服务停止并不代表 L20 解析错误 |
| UDP 已绑定但没有帧 | 在 Miiglove 开启 SDK UDP，核对 7652、目标 IP 和 `local` 坐标系 |
| 端口占用 | 关闭其他 GUI、`springvr-listen` 或调试程序，再点“重新检查 UDP” |
| Windows 防火墙提示 | 绑定 `0.0.0.0` 时可能出现；按本机或组织网络安全策略决定，不要关闭防火墙 |
| FPS 为 0、age 超时 | 检查 Miiglove 是否实际发包；150 ms 后平台会自动 DISARM |
| ARM 按钮不可用 | 展开完整性详情，修复所有失败项并确认未急停、帧未陈旧 |
| 四指正常但拇指不展开 | 五指完全张开后执行“快速张开同步（约1秒）” |
| 拇指对掌方向不准 | 完成张开同步后，在最终对掌姿势执行“拇指对掌确认（约1秒）” |
| 动作恢复后仍不跟随 | 安全设计不会自动 ARM，请重新检查完整性后显式武装 |

## 开发与验证

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
git diff --check
```

当前发布基线为 `443 passed`。左右手验证均为 `ok=true`、`mapping=sdk_urdf`、`hardware_output=false`。完整测试证据见 [docs/verification.md](docs/verification.md)。

## 项目结构

```text
assets/l20/                 左右手官方 URDF、MJCF 和 STL
config/                     L20 映射与平台配置
data/                       官方预设和可提交的样例数据
docs/                       操作手册、设计与验证记录
scripts/setup_windows.ps1   Windows 安装和冒烟检查
src/l20_official/           遥操、SpringVR、Qt、安全与反馈
src/l20_sim/                MuJoCo/PyBullet 仿真基础平台
tests/                      全项目自动化测试
```

详细文档：

- [SpringVR SDK 直映射操作手册](docs/springvr-direct-retarget-usage.md)
- [官方 L20 遥操与传感 GUI](docs/official-l20-teleop-usage.md)
- [SpringVR 三动作校准兼容模式](docs/springvr-glove-teleop-usage.md)
- [完整验证记录](docs/verification.md)

## 官方资产与许可证

- L20 协议、动作和 SDK 映射来自 [linkerhand-ros2-sdk](https://github.com/linker-bot/linkerhand-ros2-sdk)，固定提交 `5f4f36c660843f7fc26990348d49b402ed9fac48`；
- L20 URDF、MJCF、mesh 和仿真映射来自 [linkerhand-sim](https://github.com/linker-bot/linkerhand-sim)，固定提交 `539f03b2a96bd1456db0b5ff2abeee14326207d2`；
- 文件来源和 SHA-256 见 [assets/UPSTREAM.md](assets/UPSTREAM.md)；
- 项目许可证见 [LICENSE](LICENSE) 和 [LICENSES](LICENSES)；
- SpringVR/Miiglove SDK、驱动和厂商程序由其权利人提供，不包含在本仓库许可证或发布内容中。

## 本机常用命令

以下命令按本项目开发机路径整理，可直接复制到 PowerShell。运行 `springvr-listen` 前先关闭占用 7652 的 GUI。

```powershell
# 进入项目
cd D:\yezq\26.7.11_L20_controll

# 首次安装或修复环境（Python 3.12）
$Python312 = py -3.12 -c "import sys; print(sys.executable)"
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1 -PythonPath $Python312

# 验证左右手模型、映射和硬件禁用边界
.\.venv\Scripts\python.exe -m l20_official validate --hand both

# 一键检查并启动/复用 Miiglove
.\.venv\Scripts\python.exe -m l20_official springvr-check --sdk-root 'D:\yezq\Spring_SDK' --host 0.0.0.0 --port 7652 --launch

# 独立接收 100 个真实 SDK UDP 帧（需要先关闭 L20 GUI）
.\.venv\Scripts\python.exe -m l20_official springvr-listen --host 0.0.0.0 --port 7652 --count 100 --timeout 1.0

# 左手：主数据窗 + 独立安全窗 + MuJoCo
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input springvr --springvr-retarget direct --springvr-sdk-root 'D:\yezq\Spring_SDK' --viewer --dashboard --real-time --frames 0

# 右手：主数据窗 + 独立安全窗 + MuJoCo
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input springvr --springvr-retarget direct --springvr-sdk-root 'D:\yezq\Spring_SDK' --viewer --dashboard --real-time --frames 0

# 无数据手套时运行样例回放
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input replay --replay-path data\glove_sample.jsonl --tactile replay --tactile-replay-path data\tactile_sample.jsonl --viewer --dashboard --real-time --frames 600

# 全量自动化测试
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest -q

# 查看帮助
.\.venv\Scripts\python.exe -m l20_official --help
.\.venv\Scripts\python.exe -m l20_official gui --help
.\.venv\Scripts\python.exe -m l20_official springvr-check --help
```
