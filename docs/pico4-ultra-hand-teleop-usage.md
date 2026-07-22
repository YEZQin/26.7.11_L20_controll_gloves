# PICO 4 Ultra 手势遥操操作手册

> **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**
>
> 本链路只把 PICO 手部关节映射到本机 MuJoCo L20 仿真；不会打开 CAN、RS485、EtherCAT
> 或实体 L20 的输出。所有正常与错误诊断都应显示 `hardware_output=false`。

## 适用范围与前置条件

本手册对应 `--input pico`：PICO 4 Ultra 上的 Unity Android 桥接程序通过 UDP 将左右手各 26
个 XR Hands 关节位置发送给 Windows。Windows 仅接收 `--hand left|right` 选中的一只手，并且
`pico`、`camera`、`springvr` 是互斥输入模式；PICO 模式不会启动摄像头、MediaPipe、WSL、Miiglove、
SpringVR 或通用手套接收器。

- PICO 4 Ultra 必须运行 **PICO OS 5.13.0+**，并已在系统/开发者设置中允许手部追踪；
- 头显和 Windows 主机连接到同一局域网（同一 Wi-Fi/VLAN），关闭 VPN、访客网络和 AP/client isolation；
- 头显的手部追踪选择 **Hands Only**，高频手部追踪选择 **60 Hz**；
- Windows 安装 Python 环境与 Android Platform Tools（`adb`），并允许入站 UDP `15030`；
- Unity 项目使用 Unity 2022.3 LTS（本地项目版本为 `2022.3.62f3c1`）、XR Hands `1.4.0` 和固定的
  PICO OpenXR 插件提交 `3aa3e62bff41df618529eeb60ff02c29a515dafe`。

PICO 包和版本固定在仓库的 [manifest](../pico_unity_bridge/Packages/manifest.json)。上游依据为
[PICO Unity OpenXR SDK](https://github.com/Pico-Developer/PICO-Unity-OpenXR-SDK) 与
[Unity XR Hands 1.4 文档](https://docs.unity3d.com/Packages/com.unity.xr.hands@1.4/manual/index.html)。

## 配置、构建与安装头显 APK

1. 用 Unity Hub 打开仓库内 `pico_unity_bridge/`，等待 Package Manager 完成固定依赖解析；不要把
   PICO SDK 二进制复制进 Python 仓库。
2. 在 Unity 菜单执行 **L20 PICO/Configure Android Project**。它配置 Android、OpenXR、PICO 手部
   跟踪、`Hands Only`、高频 60 Hz、网络权限和包名 `com.yezqin.l20picobridge`。
3. 在 Unity 菜单执行 **L20 PICO/Build Android Development**。它会先重复验证项目配置，再构建
   `Assets/L20Pico/L20PicoBridge.unity`，固定输出为
   `pico_unity_bridge\Builds\L20PicoBridge-development.apk`。若改用 **File/Build Settings** 手工构建，
   必须在下方安装命令中替换为手工选择的实际 APK 路径。
4. 在已授权 USB 调试的头显上安装并启动：

```powershell
adb devices
adb install -r pico_unity_bridge\Builds\L20PicoBridge-development.apk
adb shell monkey -p com.yezqin.l20picobridge 1
```

安装前在头显内确认 Wi-Fi 已连接；应用会低频广播 `L20_DISCOVER_V1`，收到 Windows 的
`L20_READY_V1` 后才向该 Windows 主机单播姿态。应用暂停、退出或网络失败不会阻塞 Unity 主线程。

## Windows 网络与接收检查

确认 Windows IPv4 地址与头显在同一子网。`0.0.0.0` 表示监听本机的全部 IPv4 接口；它不是头显应
填入的目标地址，桥接程序通过发现回复自动取得该地址。

```powershell
Get-NetIPAddress -AddressFamily IPv4 | Format-Table IPAddress, InterfaceAlias
New-NetFirewallRule -DisplayName 'L20 PICO UDP 15030' -Direction Inbound -Action Allow -Protocol UDP -LocalPort 15030
```

仅在已有策略允许时创建该 Windows 防火墙规则；公司/学校网络还可能需要管理员允许 UDP 15030。
同一端口只能由一个接收者绑定：先运行监听诊断并退出，再启动 GUI。

用以下精确命令检查已选右手的 100 帧。它会显示监听地址、发现来源、序号、FPS、帧龄、有效关节数、
丢帧/乱序/拒绝计数，以及 `hardware_output=false`：

```powershell
.\.venv\Scripts\python.exe -m l20_official pico-listen --host 0.0.0.0 --port 15030 --hand right --count 100 --timeout 5
```

若在 `--timeout 5` 内没有收到有效的选中手帧，命令以非零状态退出；先检查下一节的手别、网络和防火墙，
而不是绕过安全逻辑。

## 启动仿真与安全操作

关闭 `pico-listen` 后，以右手启动完整仿真、查看器和控制台：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input pico --pico-host 0.0.0.0 --pico-port 15030 --viewer --dashboard --real-time --frames 0
```

默认 `--pico-auto-arm`：第一帧必须同时满足“已追踪、22 个必需关节完整、手别等于 `--hand`、协议解析成功、
直接几何映射成功”才会自动 ARM；四个掌骨关节索引 `6/11/16/21` 可选，不参与直接映射的必需掩码。
错误手、未追踪、坏包和退化几何不会成为控制帧。要把首次 ARM 改为人工确认，
在 GUI 命令末尾增加 `--no-pico-auto-arm`；此时先在 PICO 头显页确认流状态，再按 ARM。

任何追踪丢失、映射/协议错误或 **150 ms** 内没有有效帧，都会进入 **HOLD/DISARM**。手势恢复仅在初始
等待自动武装状态下允许首帧 auto-arm；人工 DISARM 或 E-STOP 后绝不自动重新 ARM，必须按界面流程处理。
急停优先级最高，复位急停也不会偷偷武装。

Dashboard 的“PICO 头显”页用于确认：UDP 监听/发现地址、所选手和跟踪状态、FPS/帧龄、有效关节、总帧与
拒绝/丢失/乱序计数、五指弯曲与侧摆/对掌、target/actual q16、限位饱和，以及 ARM/HOLD/E-STOP/watchdog
下一步提示。界面只展示不可变反馈，不重新计算映射。

## 离线黄金包回放与校验

`data/pico_hand_sample.bin` 是通过已测试的 Python `encode_pico_packet()` 生成的单个、固定 340 字节
右手数据包（sequence `42`、全 26 关节掩码）。其 SHA-256 为：

```text
5a5d2c6c64a9dfb9763b1ebd475445174dfdf3efced066312399c480685cf40f
```

自动化测试会校验字节数、SHA-256、Python 解码后的选中右手、以及映射所得 q20（含保留 raw20 槽
`11..14 = 255`）。可手工核对文件哈希：

```powershell
Get-FileHash data\pico_hand_sample.bin -Algorithm SHA256
.\.venv\Scripts\python.exe -m pytest tests\official\test_pico_documentation.py -q
```

## 常见问题

| 现象 | 排查与处理 |
|---|---|
| `pico-listen` 超时 | 确认 PICO OS 5.13.0+、Hands Only/60 Hz、头显与 Windows 同一局域网、UDP 15030 和 Windows 防火墙；关闭 VPN/访客网络隔离。 |
| 有发现但没有姿态帧 | 确认桥接 APK 已启动并获得手部追踪权限；摘下再戴上头显后重新伸手，让 XR Hands 报告已追踪。 |
| `WRONG_HAND` 或模型不动 | GUI 的 `--hand` 必须与实际被追踪的 left/right 一致；Windows 只接受选中手，另一只手被有意忽略。 |
| 端口无法绑定 | 退出另一个 GUI、`pico-listen` 或其他占用 UDP 15030 的程序；同一端口不支持并发监听。 |
| 很快进入 HOLD | 检查 Dashboard 的帧龄和丢失/拒绝计数；150 ms 无有效选中手帧是预期的 fail-safe，不应延长或绕过。 |
| 首帧没有驱动 | 默认只在完整有效首帧 auto-arm；若使用了 `--no-pico-auto-arm`，需人工按 ARM。人工 DISARM/E-STOP 后也需人工处理。 |
| Unity 构建或安装失败 | 复核项目锁定的 Unity 2022.3 LTS、固定 Package 版本、Android SDK/NDK/JDK 与 `adb devices` 的授权状态；重新运行 Configure Android Project 后再构建。 |

## 验收边界

已记录的软件证据覆盖 Python 协议、UDP、健康监测、直接映射、运行时互斥、CLI、Qt Dashboard、Unity 静态
契约、黄金包解码与映射。

### 2026-07-22 操作者实机验收

操作者已在 PICO 4 Ultra 上安装并保持桥接应用运行，通过头显自带手势识别驱动本机 MuJoCo：反馈为
“PICO 能够比较完美地控制 L20 仿真模型”。这确认了 APK 运行、局域网数据链和实际佩戴手势到仿真模型的
端到端可用性。该结论仅覆盖当前操作者环境中的 L20 **仿真**控制，不代表实体 L20 硬件输出已经启用或通过验收；
项目仍保持 `hardware_output=false`。
