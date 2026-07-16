# 官方 L20 遥操与传感 GUI（新分支）

本分支新增 `l20_official` 平台：使用官方 L20 URDF/MJCF、SDK 20 槽协议、MuJoCo 模型窗口、六页 Qt 控制站、五指 `12×6` 触觉图、原始轨迹、UDP 数据手套、摄像头遥操和可选 ROS2 输入。旧的 `l20_sim` 代码与命令完整保留。

摄像头 + MediaPipe + dex-retargeting 使用方法见 [L20 摄像头遥操使用说明](docs/camera-dex-retargeting-usage.md)。

> **SpringVR 数据手套入口：** [SpringVR SDK 免校准直映射操作手册](docs/springvr-direct-retarget-usage.md)。默认通过 Miiglove SDK UDP 7652 直接映射，支持一键启动与检查、五指/16 路关节反馈、48 个四元数和可选的一次张开零位；旧的[三动作校准手册](docs/springvr-glove-teleop-usage.md)继续保留。**SIMULATION ONLY / HARDWARE OUTPUT DISABLED**。

```powershell
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1
.\.venv\Scripts\python.exe -m l20_official validate --hand both
.\.venv\Scripts\python.exe -m l20_official gui --hand right
```

同时回放手部与触觉样例：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input replay --replay-path data\glove_sample.jsonl --tactile replay --tactile-replay-path data\tactile_sample.jsonl --frames 600
```

简洁完整说明见 [`docs/official-l20-teleop-usage.md`](docs/official-l20-teleop-usage.md)。平台没有 CAN、RS485、EtherCAT 或真机输出开关；GUI 顶部始终显示 `HARDWARE OUTPUT DISABLED`。

---

# LinkerHand L20 MuJoCo 仿真控制平台（保留版本）

这是一个基于 Python 和 MuJoCo 的灵心巧手 L20 仿真平台，默认同时显示：

- 官方 L20 三维模型窗口；
- 原始 20 槽动作数据点线轨迹窗口。

平台使用官方 L20 左右手 URDF、MJCF 和 STL，支持官方动作、CSV 连续轨迹、目标/实际状态日志与无窗口稳定性验证。当前版本不会连接 CAN、RS485 或 ROS2 真机。

## 快速运行

在 PowerShell 中执行：

```powershell
cd D:\yezq\26.7.11_L20_controll
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m l20_sim validate --hand both
.\.venv\Scripts\python.exe -m l20_sim run --hand right --csv data\sample_open_fist.csv --loop
```

最后一条命令会打开 MuJoCo 模型窗口和四组点线轨迹窗口。轨迹窗口显示未经滤波的 SDK 原始值：

- 槽 0–4：五指基部弯曲；
- 槽 5–9：五指侧摆；
- 槽 10：拇指旋转；
- 槽 11–14：保留槽，灰色显示；
- 槽 15–19：五指指尖弯曲。

竖直游标与模型播放时间同步，圆点是当前目标，叉号是实际关节反馈换算值。

## 常用命令

```powershell
# 验证左右手 URDF、MJCF、21 个执行器和 27 个 mesh
.\.venv\Scripts\python.exe -m l20_sim validate --hand both

# 无窗口稳定性检查
.\.venv\Scripts\python.exe -m l20_sim smoke --hand left --frames 120
.\.venv\Scripts\python.exe -m l20_sim smoke --hand right --csv data\sample_open_fist.csv --frames 2500

# 播放静态官方手势
.\.venv\Scripts\python.exe -m l20_sim run --hand left --preset OK

# 只打开模型，不打开轨迹窗口
.\.venv\Scripts\python.exe -m l20_sim run --hand right --preset 张开 --no-trajectory-window

# 显式使用兼容的 PyBullet 后端
.\.venv\Scripts\python.exe -m l20_sim smoke --backend pybullet --hand right --frames 120

# 查看全部官方手势
.\.venv\Scripts\python.exe -m l20_sim list-presets
```

模型窗口快捷键：

| 按键 | 功能 |
|---|---|
| `Space` | 暂停/继续 |
| `.` | 暂停时单步 |
| `L` | 开关循环播放 |
| `+` / `-` | 调整 0.1×–4.0× 播放速度 |
| `E` | 急停并保持测量姿态 |
| `Q` | 安全退出 |

关闭 MuJoCo 模型窗口也会结束主程序；退出时轨迹子进程会同步关闭。GUI 运行日志默认写入 `data/logs/`。

## 首次安装

支持 Python 3.10–3.12。Windows 可直接运行：

```powershell
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1 -PythonPath "C:\path\to\python.exe"
```

主要锁定依赖：MuJoCo 3.10.0、PyQt5 5.15.11、pyqtgraph 0.14.0、PyBullet 3.2.7、pytest 8.4.1。

## 模型与控制链

数据链路为：

```text
官方预设 / CSV
  -> L20 command20（0..255，保留槽 11..14）
  -> 官方 L20_JOINT_MAP
  -> 16 个独立关节 q16
  -> URDF mimic 展开为 21 个关节 q21
  -> MuJoCo 具名位置执行器
  -> 实际位置、速度、接触和稳定性日志
```

运行时使用官方配套 MJCF；URDF 用于交叉验证关节拓扑、限位和 5 个 mimic 关系。程序不会依赖固定的 MuJoCo 数字关节索引。

抖动修正包括：修复官方 20 槽映射、禁用与手指安装根部相交的 `base_link` 内部碰撞、使用 `dof_damping=0.8`、收紧 MuJoCo 关节限位约束，并保留输入变化率限制。

## 官方来源

- 协议、动作和真机接口：[linkerhand-ros2-sdk](https://github.com/linker-bot/linkerhand-ros2-sdk)，固定提交 `5f4f36c660843f7fc26990348d49b402ed9fac48`。
- URDF、MJCF、mesh 和仿真映射：[linkerhand-sim](https://github.com/linker-bot/linkerhand-sim)，固定提交 `539f03b2a96bd1456db0b5ff2abeee14326207d2`。
- 精确文件路径和 SHA-256 见 `assets/UPSTREAM.md`。

## 真机接口边界

`DisabledHardwareBackend` 会拒绝所有加载和发送操作。后续接入 L20 真机时，应新增独立 ROS2/SDK 适配器并复用当前 `command20`、限位、变化率限制和日志链路；不要在 MuJoCo 后端中直接加入 CAN 调用。

## 开发验证

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_sim validate --hand both
.\.venv\Scripts\python.exe -m l20_sim smoke --hand left --csv data\sample_open_fist.csv --frames 2500
.\.venv\Scripts\python.exe -m l20_sim smoke --hand right --csv data\sample_open_fist.csv --frames 2500
```

本机实测结果见 `docs/verification.md`。
