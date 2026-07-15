# SpringVR 数据手套驱动 L20 仿真操作手册

> **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**
> 本功能只把 SpringVR 数据手套姿态映射到 L20 MuJoCo 仿真。程序不会连接或输出到实体 L20，不创建 CAN、RS485、EtherCAT 或真机 ROS2 命令。本手册列出的 SpringVR 正常诊断及其明确处理的错误路径均输出 `hardware_output=false`；通用参数解析器或未捕获异常不在这项保证内。

## 1. 系统链路与使用边界

数据链路为：

```text
SpringVR 数据手套 → SpringVR USB 接收器 → Miiglove → UDP 1093 字节帧
→ 协议校验与完整性监测 → 张开/握拳/侧摆校准 → L20 20 槽命令
→ 安全仲裁与平滑 → MuJoCo 仿真 → target/actual q16 反馈
```

平台直接解析厂商 Unity 示例所定义的 UDP 二进制帧，不直接调用未文档化的 `SpringVR_Comm.dll`，不安装或更改驱动，也不会自动点击 Miiglove 界面。48 个骨骼四元数是方向数据；位置只来自 SDK 的 8 个身体位置字段，手指段位置若由方向重建，不能视为独立测得的位置。

## 2. 先决条件

- Windows 主机、已配置的项目 `.venv` 和可运行的 L20 MuJoCo 仿真。
- SpringVR USB 接收器与手套已通电、配对，Windows 中 `VID_7651&PID_7651` 设备和 `libusb0` 驱动可用。
- 厂商 SDK 保持在仓库外。平台会按清单核验 README、UnityPackage、Miiglove EXE 和通信 DLL 的大小及 SHA-256；文件缺失或被替换时 SDK 完整性不通过。
- 默认 UDP 监听地址为 `0.0.0.0:7652`，对应 Miiglove 的 **SDK** 输出。该端口必须未被其他程序占用；同一端口上不要同时运行 GUI 和 `springvr-listen`。CUSTOM 和广播模式分别使用 7654、7655，只有明确选择这些模式时才覆盖默认端口。

SDK 根目录按以下优先级解析，前者覆盖后者：

1. 显式参数 `--springvr-sdk-root` 或 `springvr-check --sdk-root`；
2. 环境变量 `SPRINGVR_SDK_ROOT`；
3. 默认目录 `D:\yezq\Spring_SDK`。

若 SDK 不在默认位置，可在当前 PowerShell 会话中设置：

```powershell
$env:SPRINGVR_SDK_ROOT = 'D:\yezq\Spring_SDK'
```

## 3. 启动 GUI

在项目根目录打开 PowerShell。右手、自动选择第一个持续产生有效普通姿态帧的设备：

```powershell
cd D:\yezq\26.7.11_L20_controll
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input springvr `
  --springvr-sdk-root 'D:\yezq\Spring_SDK' `
  --springvr-host 0.0.0.0 --springvr-port 7652
```

左手、固定设备 ID 2、指定校准文件：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input springvr `
  --springvr-device-id 2 `
  --springvr-calibration-path "$env:LOCALAPPDATA\L20Control\springvr_calibration\device-2-left.json"
```

`--springvr-device-id` 的范围是 1–12。省略时，同一 `(device ID, coordinate space)` 必须连续产生至少 3 个有效 `command=0` 帧才会锁定；这 3 帧的计数器与 `received_at` 都必须严格前进，相邻时间间隔必须小于 150 ms（精确 150 ms 也会重置候选）。孤立残包、候选变化、重复/倒退时间或长间隔不会被拼接选中，确认前也不会加载校准、计入健康统计或进入控制。固定 ID 时无需等待 3 帧，其他设备帧会被拒绝。若 Miiglove 已由用户启动，可增加 `--no-springvr-launch`；SpringVR 模式默认执行启动预检，但**始终默认 HOLD 且未武装**。`--frames 0` 是不限定仿真帧数，按 `Q` 或关闭窗口退出。

## 4. 一键启动 Miiglove 并检查 UDP

1. 打开控制站的“数据手套”页签，点击“启动并检查 Miiglove”。一键启动流程会核验 SDK 清单、只读检查 USB/驱动、复用已有 Miiglove 进程或启动可见窗口，并尝试绑定配置的 UDP 端口。
   每次点击都会先立即 DISARM 并进入 HOLD；无论预检成功或失败，后续有效帧都不会自动恢复武装，必须在七项门禁重新通过后由用户再次显式 ARM。
2. 平台不会操纵 Miiglove 的设置。请用户在 Miiglove 中手动打开 **“设置 → UDP”**，开启 **SDK** 输出，将“本地端 IP”和“远程端 SDK IP”设为运行 L20 的本机 IPv4，并明确选择 `local` 或 `world` 坐标系。SDK 固定对应 7652；若改用 CUSTOM/广播，L20 端口必须同步改成 7654/7655。
3. 返回“数据手套”页签。若只需重试端口绑定，点击“重新检查 UDP”。该操作会安全关闭旧 receiver、清除旧帧和会话确认，再以 Windows 独占端口语义重新绑定；成功后先显示“等待有效姿态帧”，不会用旧数据虚报协议通过。
4. 等待“原始姿态”出现递增的 `counter`、非零 FPS、合理的 `age`，并确认 `device`、`hand`、`command=0` 和 `coordinate` 与当前配置一致。

“本地监听: 已绑定”只表示平台成功绑定本地端口，不代表 Miiglove 已经发包；“协议帧”通过、计数器持续递增和 48 行四元数持续更新才证明数据已到达。Miiglove 坐标系一旦选定，校准与后续运行必须保持一致。旧版 Miiglove 重启后可能需要数秒重新连接手套，先等待约 10 秒再判定超时。

## 5. 引导式校准：张开 → 握拳 → 侧摆

校准时保持接收器、设备 ID、左右手和 Miiglove 坐标系不变。每次点击阶段按钮都会解除武装；必须严格按顺序操作。原始姿态表和完整性统计继续按 Miiglove 的实际帧率刷新，校准链路则独立按最高约 30 Hz 取样，避免 300–400 Hz 手套流在不足 0.2 秒内错误完成一个阶段。

1. **张开（30 个校准样本，约 1 秒）**：自然张开五指并保持稳定，点击“张开”，保持到当前阶段提示消失。平台收集 30 个有效样本作为基准。手指骨节的 95% 角偏差必须不大于 0.05 rad。
2. **握拳（30 个校准样本，约 1 秒）**：完整握拳并保持稳定，点击“握拳”，保持到当前阶段提示消失。平台收集 30 个有效样本，学习 15 个手指骨节的屈曲轴和行程；每个骨节相对张开的有效屈曲跨度至少为 0.15 rad。
3. **侧摆（60 个校准样本，约 2 秒）**：点击“侧摆”后，在采集期间连续让五指左右展开/并拢，并让拇指完成外展、内收和对掌动作，持续到当前阶段提示消失。平台收集 60 个有效样本，以 5%/95% 稳健端点学习五个近节的侧摆量和拇指第二个对掌分量；所需跨度均至少为 0.15 rad。

阶段成功后状态会停止显示当前采集阶段；侧摆完成且文件保存成功后显示“就绪”。失败消息显示在预检/状态区域，常见原因包括：

- 张开或握拳期间手在抖动，稳定角偏差超过 0.05 rad；
- 握拳不充分，某一骨节屈曲跨度不足 0.15 rad；
- 侧摆范围太小、只做了屈伸，或拇指没有完成独立对掌动作；
- 中途出现 150 ms 数据中断，当前阶段样本被清空；
- 样本时间必须有限且严格递增，任一间隔不得超过 150 ms；稳定采样的中位间隔不得超过 50 ms（至少 20 Hz），间隔四分位距与中位数之比不得超过 0.75，以拒绝严重抖动同时兼容稳定的 30–120 Hz 数据；
- 样本的设备 ID 或 `local`/`world` 坐标系发生变化；
- SDK 指纹缺失、校准文件不可写，或帧不是包含 48 个四元数的有效普通姿态帧。

失败后从“张开”重新开始最稳妥；“握拳”和“侧摆”不能跳过前置阶段。

## 6. 完整性通过、武装与安全操作

完成校准后，活动选中手的掌部与 15 个手指骨节，使“骨节活动”通过。只有七项完整性全部通过、校准就绪且数据新鲜时，“遥操作与诊断”页签中的“武装遥操”按钮才可用。

1. 确认“手套完整性: 7/7 通过”。
2. 切到“遥操作与诊断”，由用户显式点击“武装遥操”（ARM）。恢复数据或重新校准都不会自动 ARM。
3. “保持”（HOLD）冻结/保持安全命令；再次 ARM 前先确认数据和完整性状态。
4. “急停”（E-STOP）优先级最高；处理原因后点击“复位急停”，再检查完整性并显式 ARM。
5. 关闭 Miiglove、停止广播或连续 **150 ms** 没有有效姿态帧时，看门狗立即进入 HOLD 并 DISARM。数据恢复后仍保持未武装，必须重新点击 ARM。
6. 选中手掌及 15 个手指骨节按相邻已接受帧计算符号不变角速度；任一骨节超过 **20 rad/s** 时整帧拒绝，不更新计数器、活动参考、重定向结果或仿真目标。单独发送 RESUME 也不能绕过未 ARM 的 HOLD。

安全优先级为 `E-STOP > HOLD/WATCHDOG > SpringVR`。错设备、非 `command=0`、畸形帧、计数器倒退和身份不匹配帧只会增加拒绝统计，不进入 L20 仿真控制。

## 7. 反馈界面说明

### 7.1 连接与原始姿态

- SDK、USB、Miiglove、本地监听和驱动状态，以及由四个关键 SDK 文件生成的 fingerprint。
- 48 行四元数表：骨骼索引、官方骨骼名、归一化后的 `x/y/z/w`、归一化前的真实输入模长和健康状态；控制计算继续使用归一化四元数，选中手的掌部及 15 个骨节会高亮。
- `device`：当前设备 ID；`hand`：运行时选择的左右手；`command`：普通姿态必须为 0；`coordinate`：Miiglove 的 `local`/`world` 标志；`counter`：厂商帧计数器。
- `FPS`：最近 1 秒有效帧数；`age`：最近有效帧年龄；`总帧/有效/拒绝/丢帧/乱序/四元数错误`：累计流统计。丢帧由计数器间隙推算，倒退或重复计数器计入乱序和拒绝；协议层四元数非有限、零模长或模长越界会单独累计为“四元数错误”。

### 7.2 映射反馈

- `raw20`：重定向后的 L20 官方 20 槽原始命令，范围 0–255；保留槽 11–14 始终为 255。
- `target q16`：raw20 经官方映射得到的 16 个独立仿真关节目标弧度。
- `actual q16`：MuJoCo 当前 16 个关节实际弧度。
- `tracking error q16`：目标与实际值的逐项绝对误差。
- 武装、保持、急停和看门狗状态：用于确认当前姿态是否有资格驱动仿真。

### 7.3 七项完整性

| 状态 | 通过含义 | 未通过时先检查 |
|---|---|---|
| SDK 文件 | 四个关键文件大小和 SHA-256 与清单一致 | SDK 根目录、文件是否缺失或被替换 |
| USB 接收器 | Windows 检出 `VID_7651&PID_7651` 且状态正常 | 接收器、电源、PnP 状态、`libusb0` 驱动 |
| Miiglove | 已发现运行进程或本次成功启动 | EXE 完整性、进程启动错误 |
| 本地监听 | 本地监听端口绑定成功 | 端口占用、host/port 参数 |
| 协议帧 | 已收到新鲜、有效的普通姿态帧 | Miiglove“设置 → UDP”、目标端口、帧错误 |
| 校准 | 当前身份对应的三阶段校准已完成/加载 | 校准顺序、文件、手别、坐标系、fingerprint |
| 骨节活动 | 选中手掌和 15 个骨节相对会话参考姿态均累计移动至少 0.02 rad，并连续 3 个有效帧保持超过阈值 | 佩戴、错手、静止骨节、单帧尖峰或传感器异常 |

“手套完整性”只有 7/7 才是通过。每行四元数“正常”只说明数值和模长有效；“活动已验证/待验证”按该行骨节自己的连续确认状态显示，不再用全局完整性代替逐骨节状态。

## 8. 命令行诊断

查看实际支持的选项：

```powershell
.\.venv\Scripts\python.exe -m l20_official --help
.\.venv\Scripts\python.exe -m l20_official springvr-check --help
.\.venv\Scripts\python.exe -m l20_official springvr-listen --help
```

### 8.1 SDK、USB、进程和端口预检

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-check `
  --sdk-root 'D:\yezq\Spring_SDK' --host 0.0.0.0 --port 7652
$LASTEXITCODE
```

`springvr-check` 默认只核验 SDK、只读检查 USB/驱动和 Miiglove 进程，并短暂尝试独占绑定 UDP；**不会启动 Miiglove**，也不会等待姿态帧。只有显式增加 `--launch` 时才调用启动路径，而且 SDK、USB 与进程查询任一失败都不会创建进程：

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-check `
  --sdk-root 'D:\yezq\Spring_SDK' --host 0.0.0.0 --port 7652 --launch
```

所有必要项通过时退出码为 0，否则为 1。输出包含 `sdk_ok`、`usb_ok`、`miiglove_running`、`launched`、`udp_bound`、驱动、SDK fingerprint、消息及 `hardware_output=false`。

### 8.2 有限帧监听

先退出占用同一端口的 GUI，再执行：

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-listen `
  --host 0.0.0.0 --port 7652 --count 100 --timeout 1.0
$LASTEXITCODE
```

`springvr-listen` 只监听并校验 UDP，不启动 Miiglove、不做校准、不驱动 L20。收到指定数量的有效 `command=0` 帧后退出码为 0；绑定失败、超时、socket 错误、畸形帧、非普通姿态帧或计数器异常时退出码为 1。`--count 0` 表示持续监听；省略 `--timeout` 时接收可持续等待。正常和错误输出均明确包含 `hardware_output=false`。

## 9. 故障排查与重校准条件

### 端口占用或没有 UDP 姿态帧

```powershell
Get-NetUDPEndpoint -ErrorAction SilentlyContinue |
  Where-Object { $_.LocalPort -ge 7652 -and $_.LocalPort -le 7655 }
```

关闭占用者，或同时修改 Miiglove 输出模式与平台的 `--springvr-port`。不要让 GUI、`springvr-check` 和 `springvr-listen` 同时绑定同一端口。绑定通过但没有数据时，先检查 Miiglove **“设置 → UDP”** 的 SDK 开关、本地/远程 IP 和 7652 端口；再检查防火墙。以递增的 `counter` 和“协议帧”状态判断是否真正收到数据，不要把“本地监听已绑定”当成发包成功。

### 错手、错设备或非普通帧

- 右手不动而左手索引在变化：退出后用正确的 `--hand right|left` 重启，并使用对应手别校准文件。
- `device ... does not match ...`：核对 Miiglove 设备 ID；修正 `--springvr-device-id` 或省略它让平台重新自动选择。自动选择在本次运行锁定后不会静默换设备。
- `command ... is not a pose frame`：Miiglove 正在发送待机、校准或配置应答；恢复普通 `command=0` 姿态广播。

### 坐标系、fingerprint 或校准身份不匹配

发生下列任一情况必须重新执行张开 → 握拳 → 侧摆：

- 在 Miiglove 中切换了 `local`/`world` 坐标系；
- 更换设备 ID、左右手或重新佩戴后动作方向/量程明显改变；
- 四个关键 SDK 文件发生变化，fingerprint 与校准文件不一致；
- 校准文件缺失、格式版本错误、包含非有限数或身份字段不匹配；
- 骨节活动长期不完整，或 raw20 在标准动作下明显饱和、反向、行程不足。

默认校准文件位于：

```text
%LOCALAPPDATA%\L20Control\springvr_calibration\device-<id>-<hand>.json
```

可用 `--springvr-calibration-path` 指定其他位置。校准文件绑定设备 ID、手别、坐标系和 SDK fingerprint，不应跨身份复制使用。

### 丢帧、乱序与计数器重启

- 偶发“丢帧”表示计数器有间隙；持续增加时检查 USB、CPU 负载、Miiglove 广播和网络路径。
- 重复或倒退计数器会计入“乱序/拒绝”，不会更新控制目标。
- Miiglove 重启使计数器归零时，先等待旧流超过 150 ms 进入陈旧边界；平台随后建立新会话并接受新计数。数据恢复不会自动 ARM。

## 10. 自动软件验收

以下命令不需要真实手套，使用构造帧验证协议、健康监测、校准、启动器依赖注入、运行时、Qt 和 CLI：

```powershell
$env:QT_QPA_PLATFORM = 'offscreen'
.\.venv\Scripts\python.exe -m pytest tests\official\test_springvr_protocol.py tests\official\test_springvr_health.py tests\official\test_springvr_calibration.py tests\official\test_springvr_launcher.py tests\official\test_springvr_runtime.py tests\official\test_dashboard_qt.py tests\official\test_cli_official.py -q
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe -m l20_official validate --hand both
```

`validate --hand both` 的左右手输出都必须包含 `hardware_output=false`。自动测试通过只证明协议与软件链路，不证明当前 USB 接收器、手套、Miiglove 广播或真实动作质量已经通过。

## 11. 真实设备验收清单

只有在接收器和手套实际连接时，才能逐项记录：

- [ ] 一键预检显示 SDK、USB、Miiglove、UDP 通过；记录设备与驱动信息。
- [ ] Miiglove 已由用户在“设置 → UDP”启用广播并固定坐标系。
- [ ] 48 个四元数持续更新，模长正常，`command=0`，计数器递增，FPS/age 合理。
- [ ] 张开约 1 秒、握拳约 1 秒、侧摆约 2 秒均成功，手套完整性 7/7。
- [ ] 显式 ARM 后逐指活动，L20 仿真方向、幅度和 target/actual q16 反馈合理。
- [ ] 停止 UDP 后 150 ms 内 HOLD 并 DISARM；恢复数据后没有自动 ARM。
- [ ] E-STOP、复位和再次显式 ARM 行为正确。
- [ ] 全程输出仅进入 MuJoCo，`hardware_output=false`，未连接实体 L20。

**未连接真实硬件、未观察到有效在线帧时，不得声称真实手套采集或实机验收通过。** 可以报告自动协议、构造帧和软件链路测试结果，并把本清单保留为待硬件验收项。
