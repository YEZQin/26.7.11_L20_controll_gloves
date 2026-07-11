# LinkerHand L20 灵巧手仿真控制平台

这是一个独立的 Python + PyBullet L20 仿真平台。它使用 LinkerHand 官方左右手
URDF、STL mesh 和官方 20 槽动作数据，不需要 ROS2，也不会连接或发送 CAN 真机命令。

当前阶段提供：

- 左右手官方 L20 模型可视化；
- 18 个官方动作与一份 `张开 → 握拳 → 张开` 连续 CSV 样例；
- 20 槽 `0–255` 指令到 16 个独立弧度关节的转换；
- 5 个 mimic 关节的显式控制；
- CSV 循环播放、暂停、单步、速度倍率和急停；
- 目标角、实际角、误差、接触和碰撞 JSONL 日志；
- XML 模型验证和 PyBullet DIRECT 双手冒烟测试；
- 不可发送命令的真机后端安全占位接口。

## 当前目录直接运行

本目录已经建立并验证了 `.venv`。在 PowerShell 中执行：

```powershell
cd D:\yezq\26.7.11_L20_controll
.\.venv\Scripts\python.exe -m pip install "setuptools>=68"
.\.venv\Scripts\python.exe -m pip install --no-deps --no-build-isolation -e .
.\.venv\Scripts\python.exe -m l20_sim validate --hand both
.\.venv\Scripts\python.exe -m l20_sim smoke --hand left --frames 120
.\.venv\Scripts\python.exe -m l20_sim smoke --hand right --frames 120
```

启动右手连续样例可视化：

```powershell
.\.venv\Scripts\python.exe -m l20_sim run --hand right --csv data\sample_open_fist.csv --loop
```

启动左手官方动作：

```powershell
.\.venv\Scripts\python.exe -m l20_sim run --hand left --preset OK
```

可先查看所有官方动作名称：

```powershell
.\.venv\Scripts\python.exe -m l20_sim list-presets
```

可视化窗口快捷键：

| 按键 | 功能 |
|---|---|
| `Space` | 暂停或继续 |
| `.` | 暂停时单步 |
| `L` | 开关循环播放 |
| `+` / `-` | 调整到 `0.1×–4.0×` |
| `E` | 急停，保持测量姿态并冻结物理推进 |
| `Q` | 安全退出 |

GUI 运行默认在 `data/logs/` 写入逐帧 JSONL 日志。

## 在新的 Windows 环境安装

支持 Python 3.10–3.12。PyBullet 3.2.7 没有官方 Windows wheel，因此首次安装会使用
MSVC 源码编译，通常需要数分钟。请先安装 Visual Studio 2022 Community 或 Build Tools，
并包含“使用 C++ 的桌面开发”。然后运行：

```powershell
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1 -PythonPath "C:\path\to\python.exe"
```

脚本会建立 `.venv`、把构建临时文件限制在项目目录、安装依赖并自动验证左右手。
不要使用 Python 3.13；该版本不在本次验证范围内。

## Ubuntu / WSL

Linux 下建议 Ubuntu 22.04 + Python 3.10 或 Python 3.11；PyPI 对这两个版本提供
PyBullet wheel，无需本地编译：

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[dev]'
python -m l20_sim validate --hand both
python -m l20_sim smoke --hand left --frames 120
python -m l20_sim smoke --hand right --frames 120
python -m l20_sim run --hand right --csv data/sample_open_fist.csv --loop
```

当前 Windows 主机经检查尚未安装 WSL Linux 发行版，因此本次实际交叉验证使用了
Windows 原生 Python 3.12 + Visual Studio 2022 编译的 PyBullet。

## CLI

```text
python -m l20_sim validate --hand {left,right,both}
python -m l20_sim generate-sample [--output FILE]
python -m l20_sim list-presets
python -m l20_sim smoke --hand {left,right} [--preset NAME | --csv FILE] [--frames N]
python -m l20_sim run --hand {left,right} [--preset NAME | --csv FILE] [--loop] [--speed X]
```

`smoke` 使用 PyBullet DIRECT 模式，不打开窗口，适合安装验证。`run` 使用相同的加载、
映射和控制链路，只把连接模式切换为 GUI。

## 数据链路

```text
PresetSource / CsvSource
        ↓
L20Command20（20 槽，0–255，11–14 强制为 255）
        ↓
CommandRateLimiter
        ↓
L20Mapper → q16（16 个独立弧度关节）
        ↓
URDF mimic 展开 → q21（21 个 revolute 目标）
        ↓
PyBulletBackend（按关节名称查找，不使用固定索引）
        ↓
实际关节状态、误差、接触与日志
```

## 官方数据来源

- 模型与 mesh：<https://github.com/linker-bot/linkerhand-sim>，固定提交
  `539f03b2a96bd1456db0b5ff2abeee14326207d2`。
- 协议与动作：<https://github.com/linker-bot/linkerhand-ros2-sdk>，固定提交
  `5f4f36c660843f7fc26990348d49b402ed9fac48`。
- 详细路径、获取日期和许可证见 `assets/UPSTREAM.md` 与 `LICENSES/`。

`data/sample_open_fist.csv` 是由官方“张开”和“握拳”20 槽数据以 100 Hz、
minimum-jerk 插值生成的 4 秒样例，共 401 帧。它不是其他机械手的近似数据，因此可以
直接复用同一 `command20` 协议迁移到未来 L20 真机后端。

## 真机接口边界

`HandBackend` 定义了加载、发送目标、推进、读取状态和关闭接口。当前
`DisabledHardwareBackend` 对任何加载或发送操作都会抛出明确的
`NotImplementedError`，不会访问 CAN。后续真机适配器应实现同一接口并复用现有的
协议、映射、安全限幅和日志模块；首次真机测试仍必须执行单关节、单指、全手的分级验证。

## 开发验证

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_sim validate --hand both
.\.venv\Scripts\python.exe -m l20_sim generate-sample
.\.venv\Scripts\python.exe -m l20_sim smoke --hand left --frames 120
.\.venv\Scripts\python.exe -m l20_sim smoke --hand right --frames 120
```

完整实测结果记录在 `docs/verification.md`。
