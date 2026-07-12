# L20 MuJoCo 稳定控制与轨迹对照设计

日期：2026-07-12  
状态：已批准

## 目标

将现有 LinkerHand L20 仿真平台的默认动力学后端从 PyBullet 替换为 MuJoCo，修正 L20 20 槽协议到模型关节的官方映射，消除自碰撞引起的高速抖动和回位误差，并增加一个与三维模型同步的原始数据点线轨迹窗口。平台继续使用官方 L20 左右手模型资产，并保留明确禁用的真机输出边界，方便后续接入 `linkerhand-ros2-sdk`。

## 已确认的根因

### 协议映射错位

当前 `L20_Q16_NAMES` 按 URDF 关节语义直接排列，却没有采用官方 `linkerhand-sim` 的 `L20_JOINT_MAP`。例如官方映射要求槽 10 驱动 `thumb_joint0`、槽 5 驱动 `thumb_joint1`、槽 0 驱动 `thumb_joint2`，当前实现却让槽 0 驱动 `thumb_joint0`。因此输入动作会落到错误关节，产生动作失真和回位不到位。

### PyBullet 全自碰撞不适用于该模型

当前后端使用 `URDF_USE_SELF_COLLISION` 加载完整 STL 碰撞网格。可重复诊断中，右手模型产生约 `1.03e8 N` 的最大内部接触力，关节速度达到 `100 rad/s`，最终最大位置误差约 `1.32 rad`。关闭全自碰撞后，同一静态指令没有内部接触，最终最大位置误差约 `1.7e-10 rad`。因此高速抖动的主要动力学根因是相邻/基座网格的内部穿透和碰撞求解，而不是轨迹数据噪声。

## 上游资产和真实性边界

- 协议、20 槽语义、预设动作和未来真机接口以 `linker-bot/linkerhand-ros2-sdk` 为准。
- URDF、STL、MuJoCo MJCF 和官方映射以 `linker-bot/linkerhand-sim` 为准。
- 本次核对的上游主分支提交分别为 SDK `5f4f36c660843f7fc26990348d49b402ed9fac48` 和仿真仓库 `539f03b2a96bd1456db0b5ff2abeee14326207d2`。
- 仓库内同时保存官方 L20 URDF、配套 MJCF XML 和 27 个 STL。URDF 是拓扑、惯量、限位和 mimic 关系的校验基准；MuJoCo 运行时使用官方配套 MJCF，因为执行器、阻尼和接触配置属于 MuJoCo 模型定义。
- 加载前交叉验证左右手的模型名称、21 个 revolute 关节、5 个 mimic 关系、关节限位以及 27 个 STL。MJCF 和 URDF 不一致时拒绝启动并报告具体差异。

## 选定方案

采用“官方 MJCF 运行 + 官方 URDF 交叉验证”的 MuJoCo 后端。放弃以下两种路线：仅修补 PyBullet 虽然改动小，但不能满足 MuJoCo 要求；运行时直接导入 URDF 虽然形式上直接，但 URDF 不包含 MuJoCo 位置执行器、阻尼和接触参数，结果不如官方配套 MJCF 确定。

PyBullet 后端保留为显式可选的回归后端，但不再作为 `run` 和 `smoke` 的默认值。真机后端继续保持不可加载、不可发送的安全状态。

## 数据和控制流

核心数据流调整为：

`PresetSource / CSVSource -> command20 -> 官方槽位映射 -> q16 -> URDF mimic 展开 -> q21 -> MuJoCoBackend -> q21 measured -> recorder / trajectory monitor`

20 槽保持 SDK 原始顺序：

- 槽 0–4：五指基部弯曲；
- 槽 5–9：五指侧摆；
- 槽 10：拇指旋转；
- 槽 11–14：保留，统一归一为 255；
- 槽 15–19：五指指尖弯曲。

官方目标关节映射按名称固化，不让业务层依赖 MuJoCo 数字索引。`q16` 仍表示 16 个独立自由度；`q21` 通过 URDF 中的 5 个 mimic 关系展开，其中四指末节使用 `1.06399` 比例，拇指末节使用 `1.0`。MuJoCo 后端根据执行器的 joint 名称写入控制量。

## MuJoCo 后端

新增 `MujocoBackend` 并保持现有 `HandBackend` 生命周期：`load`、`command`、`step`、`get_state`、`hold`、`shutdown`。后端负责：

- 载入左手或右手官方 MJCF；
- 建立 joint name、qpos、qvel 和 actuator 的名称映射；
- 验证全部 21 个目标都存在且有限；
- 将目标限制在模型控制范围和 URDF 限位交集内；
- 使用官方 `kp=10` 位置执行器和 `dof_damping=0.8` 稳定基线；
- 在加载后执行 `mj_forward`，在每个固定步长执行 `mj_step`；
- 在 GUI 模式使用 MuJoCo passive viewer，在 DIRECT 模式完全无窗口；
- 从 MuJoCo contact 数据生成统一的接触记录；
- `hold` 捕获当前测量位置、清零速度并作为新目标，避免急停后继续追踪旧目标；
- 在所有异常路径中安全关闭 viewer，不影响日志落盘。

默认仿真步长使用官方模型设置；控制目标在仿真步之间保持。输入 CSV 由时间戳驱动，使用现有 minimum-jerk 数据，不按 GUI 帧率跳样。现有变化率限制继续作用于 `command20`，并增加有限值、限位、速度和稳定时间窗检查。

## 轨迹对照窗口

模型窗口之外启动一个独立的 Qt/pyqtgraph 轨迹窗口。独立窗口运行在单独进程中，避免 MuJoCo viewer 与 Qt 事件循环互相阻塞；主进程通过有界 `multiprocessing.Queue` 发送当前播放时间、原始 `command20`、映射目标和实际反馈。队列只保留最新状态，绘图延迟不得反向阻塞仿真。

轨迹窗口以输入时间为横轴，以 SDK 原始 0–255 值为纵轴，使用四组点线图：

- 五指基部弯曲（槽 0–4）；
- 五指侧摆（槽 5–9）；
- 拇指旋转和保留槽（槽 10–14，保留槽灰色）；
- 五指指尖弯曲（槽 15–19）。

窗口一次加载完整原始 CSV 轨迹并保持数据不滤波，当前播放位置用垂直游标同步。静态预设显示单个时间点。可选的目标/实际反馈使用不同线型且与原始数据明确分区，不覆盖或改写原始曲线。关闭轨迹窗口不终止仿真；关闭模型或退出 CLI 时，轨迹进程必须在超时内结束，不遗留后台进程。

## CLI 和依赖

- `run`、`smoke` 增加 `--backend {mujoco,pybullet}`，默认 `mujoco`。
- `run` 默认打开轨迹窗口，并提供 `--no-trajectory-window` 供无绘图场景使用。
- `smoke` 永远不打开 MuJoCo viewer 或轨迹窗口。
- `validate` 同时校验 URDF、MJCF、mesh 和两者的一致性。
- 错误信息明确给出缺失依赖、模型文件或模型差异，不输出 Python 内部堆栈作为普通用户的首要提示。
- 运行依赖锁定到支持 Python 3.10–3.12 和 Windows 的 MuJoCo、PyQt5 与 pyqtgraph 版本；PyBullet 作为兼容后端依赖保留。

## 日志和诊断

保留已有 JSON Lines 字段，并新增：

- `backend`；
- `q21_target`；
- `q21_velocity`；
- `max_abs_velocity`；
- `tracking_rms_error`；
- `settled`；
- MuJoCo 接触对、距离和法向力。

记录器只接收普通 Python 数值和字典，不依赖 MuJoCo 或 Qt 类型。日志写入失败应终止本次运行并给出文件路径，不能静默丢失数据。

## 测试和验收

### 映射正确性

- 使用官方 `L20_JOINT_MAP` 建立黄金测试，逐项验证 16 个独立目标和 5 个 mimic 目标。
- 明确验证槽 10 → `thumb_joint0`、槽 5 → `thumb_joint1`、槽 0 → `thumb_joint2`，以及槽 15–19 对应各指远端关节。
- 左右手方向分别与官方 `range_to_arc_left/right` 对齐。

### 模型正确性

- 左右手 URDF 和 MJCF 均可加载；
- 两种描述的 21 个 revolute 名称和限位一致；
- URDF 含 5 个 mimic，资产各含 27 个 STL；
- MJCF 的 21 个位置执行器均可按 joint 名称找到。

### 稳定性

- 左右手分别运行张开、握拳和张开→握拳→张开的无界面测试；
- 所有 qpos、qvel、控制量和接触量始终为有限值；
- 任何关节不得越过交叉验证后的限位；
- 静态目标稳定窗口内最大绝对速度低于 `0.1 rad/s`；
- 稳定窗口内独立关节 RMS 位置误差低于 `0.02 rad`；
- 回到张开姿态后必须再次满足同一误差和速度阈值；
- 不允许出现当前诊断中的 `100 rad/s` 饱和高速摆动。

### 窗口和生命周期

- 绘图数据分组、保留槽显示和游标时间均有无 GUI 单元测试；
- 队列满时丢弃旧绘图帧而不阻塞仿真；
- 子窗口关闭、主窗口关闭、键盘退出和异常退出都能回收进程；
- Windows PowerShell 下执行双窗口人工冒烟验证，并保存简洁使用说明。

### 回归

- 现有协议、CSV、minimum-jerk、急停、日志和禁用真机边界测试继续通过；
- 可选 PyBullet 后端不再启用全自碰撞，并通过有限值与静态回位回归；
- 最终在干净虚拟环境执行完整 pytest、左右手 `validate`、MuJoCo 左右手 `smoke` 和有限时间 GUI 启动检查。

## 非目标

- 本阶段不接通 CAN、USB-CAN、RS485 或 ROS2 Topic；
- 不实现真实手部相机/手套重定向；
- 不调整官方 STL 几何；
- 不实现抓取规划、触觉闭环或强化学习；
- 不把轨迹绘图窗口扩展为通用数据分析工具。

