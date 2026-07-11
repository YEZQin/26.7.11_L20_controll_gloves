# L20 灵巧手仿真控制平台设计

日期：2026-07-11

## 目标

在空工作区中建立一个可独立运行的 Python + PyBullet 仿真控制平台，使用 LinkerHand 官方 L20 左右手 URDF、mesh 和官方 20 槽动作数据。平台应可播放静态动作与连续 CSV 轨迹、可视化实际关节运动、记录目标与实际状态，并为未来 ROS2、数据手套和真机 CAN 控制保留稳定接口。

本阶段不依赖 ROS2，不发送任何硬件命令，也不下载大型人手数据集。首份在线样例输入取自官方 ROS2 SDK 的 L20 预设动作，并以 minimum-jerk 插值生成连续轨迹 CSV。这些数据与 L20 协议完全对应，避免当前阶段引入不可靠的人手到机器人重定向。

## 范围

### 本阶段包含

- 官方左右手 L20 URDF 与 STL mesh，保留来源、版本和许可证信息。
- 20 维、0–255 的 `command20` 协议模型；槽位 11–14 固定为保留值。
- 16 个独立 URDF 关节的弧度映射和 5 个 mimic 从动关节的显式展开。
- 官方手势的静态定位、连续播放、循环、暂停、单步和速度倍率。
- CSV 轨迹输入以及由官方动作生成的样例轨迹。
- PyBullet GUI 可视化和 DIRECT 无界面运行。
- 目标角、实际角、误差、接触点、碰撞数和仿真时间日志。
- 安全限幅、变化率限制和急停状态。
- 面向未来数据手套、ROS2 和硬件控制的抽象接口。
- Windows PowerShell 与 Ubuntu/WSL 使用说明、自动测试和无界面冒烟测试。

### 本阶段不包含

- ROS2 运行时依赖和 ROS2 Topic 节点。
- CAN、PCAN 或 SocketCAN 实际通信。
- FreiHAND、DexYCB 等大型数据集下载与人手姿态重定向。
- 强化学习、抓取规划或触觉闭环控制。

## 数据和资产来源

- 协议、预设动作和未来真机接口参考：`linker-bot/linkerhand-ros2-sdk`。
- URDF、mesh、左右手映射和官方仿真行为参考：`linker-bot/linkerhand-sim`。
- 项目内记录上游仓库 URL、获取日期和精确提交哈希，并保留适用许可证。
- 仓库保存本阶段运行所需的 L20 模型资产，正常运行不依赖网络。

## 架构

代码使用 `src` 布局，并按职责分离：

- `model`：解析、验证 URDF，建立名称到后端索引的映射。
- `protocol`：表示和验证 `command20`，维护有效槽位、保留槽和关节语义。
- `mapping`：在 `command20`、`q16` 和完整 revolute 关节目标之间转换。
- `input`：统一 `MotionSource` 接口，实现官方动作源与 CSV 源。
- `trajectory`：minimum-jerk 插值、播放时序和安全变化率限制。
- `backend`：统一 `HandBackend` 接口，实现 PyBullet 后端并预留硬件后端。
- `logging`：逐帧结构化记录。
- `cli`：模型校验、样例生成、无界面自检和可视化运行入口。

核心数据流：

`PresetSource / CSVSource -> command20 -> validation/safety -> q16 -> mimic expansion -> PyBulletBackend -> measured state -> recorder`

所有后端关节控制均按 URDF 名称完成。加载后通过 PyBullet API 建立名称索引，业务层不保存关节数字索引。

## 协议和映射

L20 输入保持 20 个槽位，取值范围为 0–255。有效槽为 0–10 和 15–19；11–14 是保留槽，平台将它们归一为配置中的安全默认值。

平台保留三种互不混用的表示：

- `command20`：硬件兼容的 20 维范围值。
- `q16`：16 个独立 URDF 关节的弧度目标，以关节名为键。
- `q21`：加入 5 个 mimic 后的全部 revolute 关节目标，以关节名为键。

关节上下限来自已验证的官方映射数据，并与 URDF 限位交叉检查。左右手方向单独配置。mimic 关系从 URDF 解析；若缺失、重复或指向不存在的关节，模型验证立即失败并给出具体名称。

## 播放和交互

CLI 提供四类稳定命令：

- `validate`：验证模型、mesh、关节数量、限位和 mimic。
- `generate-sample`：由官方动作生成 minimum-jerk 样例 CSV。
- `smoke`：使用 PyBullet DIRECT 加载并短时播放，适合安装检查和 CI。
- `run`：启动 PyBullet GUI，选择左右手、官方动作或 CSV。

GUI 运行时通过键盘控制暂停、继续、单步、循环、速度调整和急停；当前状态和快捷键显示在终端与 PyBullet 调试文本中。退出过程必须释放 PyBullet 连接并关闭日志文件。

## 安全和错误处理

- 非数字、非有限值、错误维度和未知动作在进入后端前拒绝。
- 所有槽位限幅到 0–255；保留槽强制改为安全默认值。
- 每个控制周期施加最大变化量限制，避免未来迁移真机时突跳。
- 急停后不接受新的运动目标；仿真保持当前安全状态。
- 硬件占位后端始终以清晰的 `NotImplementedError` 拒绝加载或发送，不接触 CAN。
- 模型、mesh 或依赖缺失时，CLI 返回非零退出码并显示可操作的错误信息。
- 日志写入项目运行目录；测试使用临时目录，不污染用户数据。

## 日志

每个控制帧保存：

- `timestamp`
- `simulation_time`
- `source`
- `gesture_name`
- `command20`
- `q16_target`
- `q16_actual`
- `q21_actual`
- `position_error`
- `contact_points`
- `collision_count`

默认采用 JSON Lines 以保留嵌套结构；样例输入使用易检查的 CSV。

## 测试和验收

自动测试覆盖：

- 左右手 URDF 和所有 mesh 可解析、可加载。
- 每只手识别 26 个 joint、21 个 revolute、5 个 fixed、5 个 mimic 和 16 个独立控制自由度。
- PyBullet 名称映射完整，业务代码不依赖固定索引。
- 20 槽到 q16 的顺序、左右手方向、限位和保留槽处理正确。
- mimic 倍率和偏置展开正确。
- 每个官方动作均为合法 20 维输入并能映射、播放。
- minimum-jerk 轨迹端点、平滑性和 CSV 往返正确。
- 安全限幅、变化率限制、急停和错误输入行为正确。
- 左右手分别在 PyBullet DIRECT 下完成加载和短时运动冒烟测试，实际关节状态可读取且为有限值。

交付前在干净虚拟环境中安装锁定依赖，执行完整测试、左右手 `validate`、样例生成和 DIRECT 冒烟命令。GUI 与 DIRECT 共用同一加载和控制路径，以无界面测试覆盖可视化运行的核心逻辑。

## 未来扩展边界

后续数据手套只新增 `GloveSource`，ROS2 只新增桥接适配器，真机只新增实现 `HandBackend` 的硬件后端。协议、映射、安全过滤、轨迹和日志模块保持不变。任何真机实现都必须显式启用，默认保持仿真模式。
