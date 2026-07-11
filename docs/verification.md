# L20 平台验证记录

验证日期：2026-07-11  
主机：Windows，Python 3.12.13，PyBullet 3.2.7（MSVC 本机编译）

## 上游数据核验

- `linker-bot/linkerhand-sim` 固定提交：`539f03b2a96bd1456db0b5ff2abeee14326207d2`
- `linker-bot/linkerhand-ros2-sdk` 固定提交：`5f4f36c660843f7fc26990348d49b402ed9fac48`
- 左右手 2 个 URDF 和 54 个 STL 与固定提交中的源文件逐文件一致。
- `data/official_presets.json` 中 18 个 L20 动作与 SDK
  `gui_control/gui_control/config/constants.py` 的 L20 配置一致。

## 源码环境测试

命令：

```powershell
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.test-tmp-final
```

最终结果：`70 passed in 6.19s`，0 失败。

覆盖内容包括：

- 20 槽输入、保留槽、NaN/Infinity 和限幅；
- 固定 SHA-256 的官方 URDF 内容、精确拓扑、关节限位、mesh 和 mimic；
- 左右手映射、逆映射和 mimic 展开；
- 官方动作、CSV、minimum-jerk、循环和首帧安全限速；
- PyBullet 双手加载、测量状态、运动和急停；
- 暂停/急停逐帧日志和 GUI 状态文本；
- CLI 模型验证、样例生成和双手冒烟。

## 双手仿真

```powershell
.\.venv\Scripts\python.exe -m l20_sim validate --hand both
.\.venv\Scripts\python.exe -m l20_sim smoke --hand left --csv data\sample_open_fist.csv --frames 240
.\.venv\Scripts\python.exe -m l20_sim smoke --hand right --csv data\sample_open_fist.csv --frames 240
```

观察结果：

- 左右手均为 26 joint、21 revolute、5 mimic、16 independent、27 个唯一 mesh；
- 左右手分别完成 240 帧、1.0000 秒 PyBullet DIRECT 仿真；
- 命令正常退出，退出码为 0。

## wheel 安装验证

构建 `l20_sim_platform-0.1.0-py3-none-any.whl`，安装到独立 `.wheel-venv`，
然后把工作目录切换到 `D:\yezq`（源码仓库之外）执行：

```powershell
python -m l20_sim validate --hand both
python -m l20_sim smoke --hand left --frames 60
python -m l20_sim smoke --hand right --frames 60
```

结果：安装包能够从虚拟环境的 `share/l20_sim_platform` 查找模型、配置和数据；
左右手验证与仿真均成功，退出码为 0。

## GUI 可视化验证

```powershell
.\.venv\Scripts\python.exe -m l20_sim run --hand right --csv data\sample_open_fist.csv --loop --frames 120
.\.venv\Scripts\python.exe -m l20_sim run --hand left --preset OK --frames 120
```

结果：NVIDIA RTX 3050/OpenGL 4.6 渲染器成功创建窗口；左右手各运行 120 帧、
0.5000 秒后正常关闭，退出码为 0。两份 JSONL 日志各包含 120 帧。

## 环境说明

当前主机没有已安装的 WSL Linux 发行版，因此没有伪造 WSL 验证结果。Linux 推荐
Ubuntu 22.04 + Python 3.10/3.11，这两个版本可以直接安装 PyPI 的 Linux wheel。
Windows 的 PyBullet 3.2.7 没有官方 wheel，本项目已在 Visual Studio 2022 下成功编译。
