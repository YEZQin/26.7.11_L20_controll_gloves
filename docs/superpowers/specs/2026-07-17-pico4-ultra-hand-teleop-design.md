# PICO 4 Ultra 手势遥操作设计

## 目标与边界

在现有 L20 MuJoCo 遥操作平台中增加独占输入模式 `pico`。用户佩戴 PICO 4 Ultra 后，头显内应用调用 PICO 官方支持的 Unity XR Hands 接口，向同一局域网内的 Windows 主机发送左右手 26 关节位姿；主机只选择 `--hand` 指定的一只手，转换为 L20 的 16 个有效独立关节并经过现有仲裁器、150 ms 看门狗、平滑器和急停逻辑驱动仿真。

`--input pico` 不启动 MediaPipe/电脑相机、WSL dex-retargeting、SpringVR/Miiglove 或普通数据手套接收器。当前功能仍为 `SIMULATION ONLY / HARDWARE OUTPUT DISABLED`，不新增真机总线输出。所有改动只保留在本地分支 `codex/pico4-ultra-hand-tracking`，不合并 `main`，不推送远端。

## 官方依据与固定版本

- PICO 官方 `picoxr/support` 把 MicroWar 列为 Unity Integration SDK 综合示例；该项目支持 PICO 4 Ultra，并通过 XR Hands 使用手部追踪。
- 官方 MicroWar 当前使用 Unity `2022.3.47f1`、XR Hands `1.4.0` 和 PICO Integration SDK `3.0.5`；其手部代码订阅 `XRHandSubsystem.updatedHands`，通过 `XRHand.GetJoint(XRHandJointID).TryGetPose` 获取关节姿态。
- 本项目选择公开、可通过 Unity Package Manager 复现的 PICO OpenXR Plugin `1.4.1`，固定到官方提交 `3aa3e62bff41df618529eeb60ff02c29a515dafe`。该版本要求 PICO OS/PUI `5.13.0+`，支持 `Hands Only` 和 60 Hz 高频手部追踪。
- Unity 包固定为 `com.unity.xr.hands=1.4.0`、`com.unity.xr.management=4.4.0`，PICO 包自身固定依赖 `com.unity.xr.openxr=1.8.2`。

PICO SDK 仅作为 Unity 官方 Git 依赖引用，不复制 SDK 二进制到 Python 仓库。

## 方案比较与选择

### 方案 A：Unity XR Hands 头显桥接 + UDP + Python 直接几何映射（采用）

优点是完全走 PICO 官方 Unity/OpenXR 支持链，PICO 4 Ultra 可在头显端以 60 Hz 产生 3D 关节位置；Python 端不需要相机、WSL 或厂商 DLL。UDP 数据量小、延迟低，主机和头显职责清晰，协议可离线回放和自动测试。

### 方案 B：Native OpenXR Android APK + UDP（不采用）

依赖更少、理论开销最低，但需要 Android NDK、OpenXR loader 和 PICO 原生扩展生命周期管理，开发和设备构建成本明显更高，而本项目并不需要渲染或原生级延迟优化。

### 方案 C：PICO 只发送关键点，再复用相机 WSL dex-retargeting（不采用）

可复用现有优化器，但会把 PICO 模式再次绑定到相机链的 WSL/Pinocchio 环境和冷启动开销，不符合“独立第三种输入流”的目标。PICO 已提供尺度稳定的 3D 关节，因此直接几何映射更合适。

## 总体架构

```text
PICO 4 Ultra 摄像头/系统手势算法
  -> PICO OpenXR Plugin + Unity XR Hands（26 joints，最高 60 Hz）
  -> PicoHandUdpBridge（Android APK）
  -> UDP 自动发现/单播，L20PICO v1 二进制帧
  -> PicoUdpReceiver + PicoHealthMonitor
  -> PicoHandRetargeter（位置几何 -> L20 q16）
  -> SourceFrame(source="pico")
  -> ControlArbiter / 150 ms watchdog / CommandSmoother
  -> MuJoCo L20 + Qt 反馈页
```

头显在端口 `15030` 广播 ASCII 发现包。Python 接收器以同一端口回复主机地址，头显随后只向该主机单播姿态。若未收到回复，头显继续低频发现，不以 60 Hz 广播姿态。

## L20PICO v1 协议

姿态数据使用固定 340 字节、小端二进制结构：

```text
<8sBBHIQI78f
magic[8] = "L20PICO\0"
version  = 1
hand     = 0(left) | 1(right)
flags    = bit0 tracked
sequence = uint32（每只手独立递增）
source_time_us = uint64（头显单调时钟，仅诊断）
joint_mask = uint32（bit 0..25 对应 Wrist..LittleTip）
positions = 26 * (x,y,z) float32，Unity tracking-space 米制坐标
```

发现包为 `L20_DISCOVER_V1`，主机回复 `L20_READY_V1`。解析器拒绝错误长度、magic、版本、手别、非有限坐标和缺少关键关节的帧。主机不使用头显时钟做安全超时，而使用本地 `received_at`，避免两台设备时钟不同步。

## 关节映射

XR Hands 的 26 个关节按标准顺序传输。主机用 Wrist、Palm、四指 MCP/PIP/DIP/Tip 和拇指四段建立掌心局部正交基，所有角度只依赖相对向量，因此不受头显位置、朝向、用户站姿和整体手尺度影响。

- 食指、中指、无名指、小指：掌面内近节方向映射到 `joint0` 侧摆；近节离开掌平面的角度映射到 `joint1`；PIP/DIP 的累计弯曲映射到 `joint2`。
- 拇指：掌面外展映射到 `thumb_joint0`，向掌心/小指方向的对掌量映射到 `thumb_joint1`，MCP 和 IP 弯曲分别映射到 `thumb_joint2/3`。
- 以现有官方张开手 raw20/q16 为零位，使用固定死区、手别镜像和官方 URDF 软限位。保留槽位 11..14 为 255。
- 任何退化掌基、缺失关键关节、非有限计算或映射失败都会拒绝当前帧并 DISARM/HOLD，不沿用无法解释的新目标。

该映射不要求用户执行初始化动作。个体手形差异由尺度不变角度和张开死区吸收；更高精度的个体标定不纳入本次最小可用范围。

## 运行时、安全和独占性

`RuntimeConfig.input`、`ControlMode`、CLI 与 Dashboard 增加 `pico`。只有 `pico` 模式绑定 PICO UDP：

- 不创建相机进程；
- 不启动/检查 Miiglove；
- 不绑定 SpringVR 7652 或普通 glove 15020；
- 不加载 WSL 优化器。

第一帧完整、匹配手别且映射成功的数据可按默认 `--pico-auto-arm` 自动 ARM，与当前相机体验一致；可用 `--no-pico-auto-arm` 改为人工 ARM。追踪标志变为 false、手别/会话异常、解析/映射错误或 150 ms 内无有效帧时立即 HOLD/DISARM。数据恢复后，只有自动 ARM 仍处于首次等待状态时才允许自动武装；发生急停或人工 DISARM 后绝不擅自重新 ARM。

PICO 使用 `3000 raw-unit/s` 平滑速率，既允许 60 Hz 追踪，又保留速度边界。急停始终具有最高优先级。

## 反馈与诊断

新增 `pico-listen` 命令用于设备接入前验证，输出监听地址、发现来源、选中手、序号、FPS、帧龄、有效关节数、丢帧/乱序/拒绝计数和 `hardware_output=false`。

Qt 控制站新增“PICO 头显”页，显示：

- UDP 监听与已发现头显地址；
- 左/右手追踪、FPS、帧龄、序号、有效关节数；
- 总帧、有效、拒绝、丢失和乱序计数；
- 五指弯曲/侧摆或对掌百分比；
- target/actual q16、最大跟踪误差；
- ARM/HOLD/E-STOP/watchdog 状态和明确的下一步提示。

UI 只渲染不可变 `PicoFeedback`，不重新计算映射。

## Unity 头显端项目

仓库新增独立 `pico_unity_bridge/` Unity 项目：

- `Packages/manifest.json` 固定官方 PICO OpenXR Git 提交和 XR Hands 版本；
- `PicoHandUdpBridge.cs` 负责子系统订阅、发现、序列号和二进制封包；
- `PicoBridgeBootstrap.cs` 在场景加载前自动创建桥接对象和状态显示，不依赖用户手工挂脚本；
- Editor 配置脚本提供 `L20 PICO/Configure Android Project`，启用 Android/OpenXR/PICO Hand Tracking、Hands Only 和 60 Hz；
- 最小场景和构建设置随项目提供；APK 包名固定为 `com.yezqin.l20picobridge`。

头显端同时发送两只已追踪的手，Windows 的 `--hand left|right` 决定哪只手获得控制权。应用退出/暂停时关闭套接字；网络失败只更新状态并继续发现，不阻塞 Unity 主线程。

## 测试与验收

自动化测试覆盖：

- 340 字节协议金样、C#/Python 常量一致性、错误长度/版本/NaN/关节掩码；
- UDP 发现应答、非阻塞接收、关闭和端口错误；
- open/fist/单指弯曲/四指侧摆/拇指对掌、左右手镜像、退化几何和官方限位；
- health 的 FPS、丢帧、乱序、重复、stale 和 tracking lost；
- runtime 只启动 PICO、自动 ARM、人工禁用自动 ARM、150 ms watchdog 和清理；
- CLI 默认值、`pico-listen`、Dashboard 反馈页；
- Unity 包版本、提交 SHA、Android 权限/功能配置、26 关节顺序和协议结构静态校验。

完成前运行全量 pytest、左右手官方模型校验、PICO 协议回放、`git diff --check`。当前机器若没有 Unity Editor 或 PICO 4 Ultra，只能声明源码/协议/离线链路通过；APK 真机手势方向与佩戴体验必须在用户设备验收后确认，不能虚报。

## 非目标

- 不控制实体 L20；
- 不同时融合 PICO、相机和数据手套；
- 不采集或传输 PICO 相机图像；
- 不接入 PICO 手柄、身体追踪、眼动或头部位姿；
- 不加入互联网中继、加密、跨网段穿透或多人会话；
- 不合并 `main`，不推送 GitHub。
