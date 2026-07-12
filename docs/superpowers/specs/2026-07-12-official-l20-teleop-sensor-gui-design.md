# 官方 L20 遥操与传感 GUI 设计

日期：2026-07-12
状态：已批准
目标分支：`codex/official-l20-teleop-sensors`

## 目标

在完整保留现有 `l20_sim` 平台、命令和文件的前提下，新增一个与 LinkerHand 官方 ROS2 SDK、官方仿真仓库和 L20 产品手册一致的运行层。新平台必须使用官方 L20 URDF 作为拓扑、关节限位和机械耦合的权威来源，使用官方配套 MJCF 驱动 MuJoCo，通过官方 20 槽协议控制手指，并提供统一 GUI 显示模型、关节控制、原始轨迹和五指压感图像。

平台同时预留厂商无关的数据手套实时输入接口。数据手套的原始关节数据必须先被记录、验证和校准，再驱动仿真；本阶段不得通过 CAN、RS485、EtherCAT 或 ROS2 SDK 控制真实硬件。

## 分支和兼容性

- 新工作在 `codex/official-l20-teleop-sensors` 分支完成。
- 原分支 `feature/l20-sim-platform` 保持在已验证提交，不重写历史。
- 不删除、重命名或覆盖现有 `src/l20_sim` 文件。
- 原有 `l20-sim` 命令和现有测试继续工作。
- 新功能放在独立的 `src/l20_official` 包中，并提供 `l20-official` 命令。
- 可复用现有 `l20_sim` 中的协议、模型校验、映射、MuJoCo 后端和日志能力；需要不同生命周期时通过组合或子类扩展，不把官方 GUI、ROS2 或手套逻辑塞回旧模块。

## 权威资料和固定版本

### 官方 ROS2 SDK

- 仓库：`https://github.com/linker-bot/linkerhand-ros2-sdk`
- 固定提交：`5f4f36c660843f7fc26990348d49b402ed9fac48`
- 使用内容：
  - L20 20 槽名称、默认位置和官方预设；
  - `/cb_{hand}_hand_control_cmd` 原始位置 Topic；
  - `/cb_{hand}_hand_control_cmd_arc` 弧度位置 Topic；
  - `/cb_{hand}_hand_state` 状态 Topic；
  - `/cb_{hand}_hand_matrix_touch` 五指矩阵压力 JSON；
  - `/cb_{hand}_hand_matrix_touch_mass` 五指压力和值 JSON；
  - `pressure_diagram` 的五指波形和热力图行为。

### 官方仿真仓库

- 仓库：`https://github.com/linker-bot/linkerhand-sim`
- 固定提交：`539f03b2a96bd1456db0b5ff2abeee14326207d2`
- 使用内容：左右手 L20 URDF、MJCF、STL、`L20_JOINT_MAP`、`L20_JOINT_ARC` 和 MuJoCo 执行器顺序。

### 产品手册

- URL：`https://cdn.robotshop.com/rbm/790bbab7-d10c-4803-a563-eb90579ac7e8/e/e5cbfecd-9ada-423d-bd34-720670d666cd/b80277ac_l20-product-manual.pdf`
- 用于核对主动/被动自由度、机械连杆耦合、指尖触觉和可选视觉配置。

仓库内保存一份机器可读的 `config/official_l20_manifest.json`，记录上述提交、源文件路径、SHA-256、20 槽语义、Topic 和传感器形状。运行时不依赖网络。

## 不能虚构的硬件能力

- L20 URDF 中的掌体是固定 `base_link`，没有掌心驱动关节。
- L20 CAN 驱动提供五指 `12×6` 矩阵；`get_touch()` 源码明确把最后一个掌心值设为 0 并注明掌心当前不可用。
- 因此 GUI 默认只显示拇指、食指、中指、无名指和小指五个压感矩阵。
- 掌心面板默认显示“L20 官方接口无掌心压感数据”。只有数据源实际携带合法 `palm_matrix` 时才动态启用，供未来型号或扩展硬件复用。
- 产品手册提到相机属于可选配置，但当前 ROS2 SDK 没有可复用的 L20 图像 Topic 或相机数据结构。本阶段仅定义 `VisionSource` 接口，不伪造相机流或宣称已经实现视觉传感。
- 掌体六维姿态属于机器人腕部/机械臂控制，不混入 L20 的 `command20`。本阶段保存和显示 `PalmPose`，但固定基座 L20 模型不会因手套掌姿数据而改变世界位姿。

## 总体架构

新增包按职责拆分：

- `official_model`：加载清单，交叉验证 URDF、MJCF、mesh、执行器、限位和 mimic。
- `official_protocol`：表示官方 raw20、arc20、q16 和 q21，提供有类型的双向转换。
- `control_sources`：手动 GUI、官方预设、CSV、UDP 手套、JSONL 回放和可选 ROS2 输入。
- `arbitration`：选择唯一活动输入源并执行急停、看门狗、限位和变化率限制。
- `simulation`：组合官方模型、MuJoCo 后端、输入仲裁、状态输出和仿真触觉生成。
- `tactile`：验证五指矩阵、计算和值、接收 SDK JSON、生成仿真触觉和发布 GUI 快照。
- `dashboard`：Qt/pyqtgraph 控制站，运行在独立进程，通过有界队列与仿真通信。
- `ros2_bridge`：可选依赖，仅在系统已有 `rclpy` 时加载官方 Topic。
- `vision`：只定义未来图像源契约和“未配置”状态。
- `cli`：提供验证、GUI、UDP 监听和手套数据回放入口。

默认数据流：

`GUI/预设/CSV/手套/ROS2 -> SourceFrame -> 仲裁与安全 -> OfficialCommand20 -> q16 -> URDF mimic -> q21 -> MuJoCo -> 状态/接触 -> 轨迹与压感 GUI`

## 官方控制协议

`OfficialCommand20` 保留 20 个槽，不用“20 自由度”宣传语代替实际控制结构：

- 0–4：拇指、食指、中指、无名指、小指根部弯曲；
- 5–9：五指侧摆；
- 10：拇指横摆/旋转；
- 11–14：保留，标准化为 255；
- 15–19：五指指尖/末端弯曲。

原始范围为 `0..255`。GUI 使用 SDK 中的中文名称、L20 默认位置和官方预设。左右手方向、槽到关节映射和弧度上下限分别与 SDK `range_to_arc_*_l20`、仿真仓库 `L20_JOINT_MAP` 和官方 URDF 交叉测试。

### 官方映射冲突解析

两个官方仓库在拇指槽 5/10 上存在可复现冲突：`linkerhand-sim` 的 `L20_JOINT_MAP` 把槽 10 接到 `thumb_joint0`、槽 5 接到 `thumb_joint1`；但 SDK 的槽语义和弧度范围与 URDF 限位对应时，槽 5 的 `[-0.297, 0.683]` 对应 `thumb_joint0`，槽 10 的 `[0.122, 1.78]`（右手下限为 0）对应 `thumb_joint1`。

默认采用 `sdk_urdf` 映射，以“SDK 槽名称与弧度范围 → 相同范围的 URDF 关节 → 关节轴/手势视觉核验”为优先规则：

- 槽 5 → `thumb_joint0`；
- 槽 10 → `thumb_joint1`；
- 槽 0 → `thumb_joint2`；
- 槽 15 → `thumb_joint3`，再通过 URDF mimic 驱动 `thumb_joint4`。

原 `linkerhand-sim` 表作为 `legacy_sim` 对照配置保留，只用于自动差异报告和 GUI 诊断，不作为默认控制路径。`l20-official validate` 必须打印该上游冲突、当前选择和逐项证据，防止后续上游更新时静默改变拇指行为。官方张开、握拳、OK 和对指预设需要在左右手模型中进行截图或人工视觉核验，确认拇指外展、对掌和弯曲语义正确。

同时支持两种外部表示：

- `raw20`：官方硬件兼容范围值，首选的 GUI、UDP 和未来真机边界；
- `arc20`：官方弧度 Topic 兼容数组，保留 20 槽，其中保留槽不参与控制。

进入 MuJoCo 前统一转为 16 个独立 URDF 关节，再依据 URDF 的 5 个 mimic 关系展开为 21 个转动关节。所有后端按关节名称查找执行器，不依赖固定数字索引。

## GUI 设计

MuJoCo viewer 保持为三维模型窗口。另开一个 `L20 Control Station` Qt 窗口，包含四个页签。

### 关节控制

- 20 个官方命名滑块，范围 0–255；
- 左/右手、输入模式和运行状态；
- 张开、握拳、OK、点赞等官方预设；
- 播放、暂停、循环、速度、保持和急停；
- 当前 raw20、目标弧度、实际弧度和跟踪误差；
- 保留槽可见但禁用编辑。

滑块更新最多以 30 Hz 发往仲裁层，与官方 GUI/Topic 使用方式一致；Qt 绘制不得阻塞 MuJoCo 固定步长。

### 触觉传感

- 五个 `12×6` 指尖热力图；
- 与官方 `pressure_diagram` 一致的上下方向，第 0 行显示在顶部；
- 五指各 100 点压力和值波形；
- 最大值、峰值 taxel、矩阵尺寸、数据年龄和来源标签；
- 掌心面板显示不可用状态，收到合法 `palm_matrix` 后才启用；
- 硬件 JSON 保留原始值，不用自动归一化后的图像替代日志数据。

### 原始轨迹

保留现有 20 槽点线轨迹、目标标记、实际反馈和时间游标。实时输入模式使用滚动时间窗，录制/CSV 模式显示完整轨迹。

### 遥操作与诊断

- 数据手套连接状态、模式、地址、帧率、延迟和丢帧计数；
- 张开、握拳和侧摆中位校准；
- 最近原始帧、映射后 raw20、限位情况和看门狗状态；
- 可选掌体 `PalmPose` 只显示和记录；
- 明确显示“SIMULATION ONLY / HARDWARE OUTPUT DISABLED”。

Dashboard 运行在单独进程。仿真快照和普通连续控制各使用 `Queue(maxsize=1)` 的最新值通道；急停、保持、模式切换和退出使用独立的可靠事件队列。旧绘图帧和旧连续滑块帧允许丢弃，安全事件不得被普通快照覆盖。关闭任一窗口时必须在有限超时内回收另一进程。

## 触觉数据源

统一 `TactileFrame`：

```text
timestamp: float
hand: left | right
source: simulated | udp | ros2 | replay
matrices: thumb/index/middle/ring/little -> 二维有限数数组
optional palm_matrix: 二维有限数数组
```

首批实现：

- `SimulatedTactileSource`：把 MuJoCo 指尖接触点和法向力投影到五个 `12×6` 网格，明确标注为模拟值，不宣称与真实传感器标定等价；
- `UdpTactileSource`：接收与 SDK JSON 字段一致的 UDP 数据；
- `ReplayTactileSource`：回放 JSONL；
- `Ros2TactileSource`：可选订阅 `/cb_{hand}_hand_matrix_touch` 和 mass Topic；
- `NoTactileSource`：稳定输出“未配置”，而不是随机数据。

矩阵尺寸允许官方文档提到的其他合法形状进入通用显示，但 L20 CAN 默认严格验证为 `12×6`。缺字段、非二维、非有限值、时间戳倒退或超过配置范围的帧被拒绝并计数；最后一帧超过 500 ms 后 GUI 标记为 stale。

## 数据手套实时输入

统一 `GloveFrame`：

```json
{
  "timestamp": 0.0,
  "sequence": 1,
  "hand": "right",
  "mode": "command20",
  "joints": [20个原始值],
  "palm_pose": [0, 0, 0, 0, 0, 0, 1]
}
```

`mode` 支持：

- `command20`：手套或上游重定向程序已经生成官方 20 槽，直接验证后使用；
- `named_joints`：输入具名人手关节角，通过校准配置映射到 L20 raw20。

首批传输：

- UDP JSON，默认监听本机地址和可配置端口；
- JSONL 原始录制与确定性回放；
- 可选 ROS2 `sensor_msgs/JointState`；
- 厂商专用 SDK 通过 `GloveTransport` 和 `GloveRetargeter` 插件接口接入。

无厂商定义时不猜测关节顺序。`named_joints` 必须带名称或显式配置；否则拒绝帧。原始帧、校准参数和映射后 raw20 分开记录，便于重新标定。

### 校准和安全

- 校准保存张开、握拳和侧摆中位，线性映射到每个官方槽的安全范围；
- 输入帧可高于 30 Hz，仲裁层以最新有效帧最多 30 Hz 更新控制目标；
- MuJoCo 继续按固定小步长运行并保持最近目标；
- 超过 150 ms 没有新手套帧时触发 watchdog，保持最近测量姿态并退出 armed 状态；
- 序号倒退、时间戳倒退、NaN/Infinity、错手、错维度和异常跳变都不会进入后端；
- 优先级为 `E-STOP > HOLD/WATCHDOG > 当前显式选择的输入源`；
- 手动、预设、CSV、手套和 ROS2 中任一时刻只有一个活动源；切换源先保持，再从当前姿态平滑接管。

## ROS2 兼容边界

默认安装不依赖 ROS2。`ros2_bridge` 使用延迟导入：系统没有 `rclpy` 时，其余 GUI、MuJoCo、UDP 和回放功能完整可用，并显示可操作的依赖提示。

可选桥接：

- 订阅 raw 控制 `/cb_{hand}_hand_control_cmd`；
- 订阅 arc 控制 `/cb_{hand}_hand_control_cmd_arc`；
- 发布仿真状态 `/cb_{hand}_hand_state_sim`；
- 订阅五指压感 JSON 和 mass Topic；
- 为数据手套订阅独立的 `/glove/{hand}/joint_state`，不冒充官方手状态 Topic。

即使 ROS2 可用，本阶段也不实例化官方 CAN 驱动或向 `/cb_{hand}_hand_control_cmd` 发布真机命令。

## CLI

新增入口：

```text
l20-official validate --hand both
l20-official gui --hand right [--input manual|udp|replay|ros2]
                         [--tactile simulated|udp|replay|ros2|none]
l20-official glove-listen --hand right --host 127.0.0.1 --port 15020
l20-official glove-replay FILE --hand right
l20-official tactile-replay FILE --hand right
```

`gui` 默认组合手动控制、MuJoCo viewer、仿真触觉和控制站，不需要 ROS2 或外部设备即可启动。

## 错误处理和日志

- 模型、映射或官方清单不一致时启动失败，并列出具体文件、关节或槽位；
- GUI 子进程异常必须反馈主进程，不能静默只剩模型窗口；
- UDP 解析错误只丢弃单帧并增加计数，不终止仿真；
- recorder 写入失败立即停止本次运行，避免误以为数据已经保存；
- 日志包含输入源、原始 glove 帧、raw20、q16、q21、状态、触觉矩阵摘要、延迟、watchdog、模式切换和急停；
- 矩阵完整数据保存到独立压缩记录，逐帧主日志只保存和值、峰值和引用，避免 JSONL 过大。

## 测试和验收

### 回归

- 当前 99 项测试继续通过；
- `l20-sim` 的 CLI、MuJoCo、PyBullet、轨迹和日志行为不变。

### 官方一致性

- 左右手官方资产 SHA-256、21 个 revolute、5 个 mimic、16 个独立关节和 27 个 STL 均通过；
- SDK 20 槽默认值和全部官方预设逐值一致；
- raw20/arc20 与 SDK 映射函数黄金测试一致；
- 非拇指 q21 与官方仿真映射一致；拇指按已记录的 `sdk_urdf` 冲突解析规则，并与 SDK 弧度范围、URDF 限位、mimic 和执行器名称一致。

### GUI 和触觉

- Qt offscreen 测试覆盖四个页签、20 个滑块、禁用保留槽和五个热力图；
- `12×6` 图像方向、峰值坐标、和值和 stale 状态正确；
- 模拟、UDP、回放、无传感器四种来源可切换；
- 掌心面板不会把缺失数据显示为真实压力；
- 有限时间双窗口运行退出码为 0，无残留 Python 进程。

### 手套遥操

- UDP command20 能实时驱动左右手模型；
- named-joint 模式必须经过校准和显式关节名；
- 记录后回放产生相同 raw20 序列；
- 验证 30 Hz 控制更新、150 ms watchdog、序号/时间戳/有限值检查和源切换保持；
- GUI 显示帧率、端到端延迟和丢帧数；
- 所有真机输出后端继续被测试为禁用。

### 动力学

- 左右手官方张开、握拳、预设和手套回放状态均有限；
- 稳定窗口最大绝对速度低于 `0.1 rad/s`；
- q16 RMS 误差低于 `0.02 rad`；
- 动态软限位容差低于 `0.001 rad`；
- 不重新引入 base-link 内部碰撞或 100 rad/s 高速摆动。

## 非目标

- 不接通真实 CAN、RS485 或 EtherCAT；
- 不实现未公开协议的 L20 相机流；
- 不把 PalmPose 发送到机器人手臂；
- 不宣称 MuJoCo 接触热力图等价于真实 72 taxel 标定；
- 不实现强化学习、视觉重定向或特定商业手套 SDK；
- 不修改官方 URDF、STL 几何或机械耦合关系。
