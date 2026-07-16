# SpringVR SDK 免校准直映射操作手册

> 本分支默认直接使用 Miiglove 的 SDK UDP 姿态控制 L20 MuJoCo 仿真，不要求执行“张开 → 握拳 → 侧摆”初始化。程序始终显示 **SIMULATION ONLY / HARDWARE OUTPUT DISABLED**，不会向实体 L20 输出命令。

## 1. 数据链路

```text
SpringVR 手套 → USB 接收器 → Miiglove → SDK UDP 7652
→ 1093 字节协议与 48 个局部四元数校验 → 16 路 L20 关节直映射
→ 安全仲裁/看门狗 → L20 MuJoCo 仿真
```

Miiglove 继续负责读取 USB 和厂商姿态解算。L20 不争抢 USB、不安装驱动，也不直接加载缺少头文件和调用约定的 `SpringVR_Comm.dll`。

## 2. 启动

在 PowerShell 中执行：

```powershell
cd D:\yezq\26.7.11_L20_controll
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input springvr `
  --springvr-retarget direct --springvr-sdk-root 'D:\yezq\Spring_SDK' --frames 0
```

`direct` 是默认值，因此也可省略 `--springvr-retarget direct`。右手把 `--hand left` 改为 `--hand right`。若要锁定设备，可增加 `--springvr-device-id 1`；省略时平台会用连续 3 帧自动确认设备。

控制站启动后默认 **HOLD 且未武装**。程序会复用已运行的 Miiglove；若未运行，“启动并检查 Miiglove”会核验 SDK、USB 和驱动后启动厂商程序，并绑定 `0.0.0.0:7652`。

## 3. Miiglove 设置和一键检查

1. 保持 USB 接收器和手套连接。
2. 在 Miiglove 的“设置 → UDP”中开启 **SDK** 输出，端口使用 `7652`，坐标系推荐 `local`。
3. 在 L20“数据手套”页点击“启动并检查 Miiglove”。
4. 若 Miiglove 已运行但刚改过 UDP 设置，点击“重新检查 UDP”。
5. 等待“协议帧”通过、计数器持续递增、FPS 为非零。

“本地监听已绑定”只说明端口可用，不等于 Miiglove 已发包。收到数据必须同时看到协议帧通过、正数帧龄和递增计数器。同一时刻不要让 GUI 与 `springvr-listen` 同时占用 7652。

## 4. 直接使用，不做初始化

收到第一批有效 SDK 姿态帧后，页面显示“SDK 直映射：就绪”。此时不需要点击张开、握拳或侧摆：

- 拇指显示外展、对掌、近节和远节 4 路；
- 食指、中指、无名指和小指各显示侧摆、近节弯曲和中/远节弯曲 3 路；
- 五指摘要显示弯曲百分比和带正负号的侧摆百分比；
- 每路关节显示 `0–100%`、`正常`、`死区`或`限位`；
- 48 个原始四元数、模长和逐骨骼状态保留在“原始姿态（高级）”，勾选后展开。

直接模式的七项完整性为：SDK 文件、USB 接收器、Miiglove、本地监听、协议帧、SDK 直映射、16 路关节数据。七项全部通过且数据未陈旧时，ARM 按钮才可用。

## 5. 可选：一次“张开零位”

只有在自然张开时仍看到明显弯曲偏置，才需要执行：

1. 保持五指自然张开且稳定。
2. 点击“张开手并设为本次零位”。平台立即 DISARM。
3. 稳定保持约 1 秒，等待状态变为“会话张开零位”。
4. 再次检查五指条形图，然后由用户重新 ARM。

零位使用 30 个等间隔样本，要求同一设备、同一坐标系、时间严格递增、相邻间隔小于 150 ms，且选中手的 15 个骨节波动不超过 0.05 rad。失败时旧零位保持不变。UDP 陈旧、重新检查连接或重新绑定端口会取消正在进行的采集。

该零位只在当前进程内存中有效，不写校准文件；重启后恢复 SDK 默认。也可随时点击“恢复 SDK 默认零位”，该操作同样会 DISARM。

## 6. 开始和停止控制

1. 确认红色横幅仍显示 `SIMULATION ONLY / HARDWARE OUTPUT DISABLED`。
2. 确认七项完整性全部通过，五指弯曲方向与佩戴者一致。
3. 点击“遥操作与诊断”页或摄像头控制栏中的 ARM。
4. 手套动作驱动 MuJoCo 中的 L20；目标/实际值继续显示在高级反馈中。
5. HOLD 暂停跟随，E-STOP 进入急停。关闭 Miiglove或连续 150 ms 无有效帧时，看门狗自动 HOLD 并 DISARM。

数据恢复、重新绑定、设置零位或复位零位都不会自动 ARM，必须由用户再次明确点击。

## 7. 反馈含义

| 显示 | 含义 | 异常时处理 |
|---|---|---|
| FPS / age | 接收帧率和最后有效帧年龄 | FPS 为 0 时检查 Miiglove SDK 输出；age 超时会自动 DISARM |
| 丢帧 / 乱序 / 拒绝 | 厂商计数器间隙、倒退和无效协议帧 | 持续增长时检查 USB、CPU、UDP 设置和设备 ID |
| 弯曲 / 侧摆 | 五指汇总动作，范围约为百分比 | 手别相反时用正确的 `--hand` 重启 |
| 死区 | 当前变化很小，命令保持中立 | 正常现象，可抑制静止抖动 |
| 限位 | 映射请求超出 L20 URDF 安全范围并已限幅 | 检查佩戴和动作幅度；必要时用张开零位 |
| 48 四元数 | Miiglove 提供的真实局部骨骼方向 | 模长异常或数量不是 48 时该帧被拒绝 |

## 8. 快速自检与排障

先关闭占用 7652 的 L20 GUI，但保持 Miiglove 运行，再接收 100 帧：

```powershell
.\.venv\Scripts\python.exe -m l20_official springvr-listen `
  --host 0.0.0.0 --port 7652 --count 100 --timeout 1.0
```

成功时计数器连续前进且命令退出码为 0。常见问题：

- **UDP 已绑定但无数据**：Miiglove 中开启“设置 → UDP → SDK”，核对目标 IP 和 7652；不要选择仅 CUSTOM 7654 或广播 7655。
- **端口占用**：关闭另一份 GUI、`springvr-check` 或 `springvr-listen`，再点击“重新检查 UDP”。
- **动作完全不变**：展开 48 四元数，活动手指并观察对应行是否变化；若原始值不变，问题在手套/Miiglove 上游，而不是 L20 映射。
- **手别不一致**：用正确的 `--hand left|right` 重启。运行中不会静默切换手别或设备。
- **数据恢复后仍不能跟随**：这是安全设计；确认完整性后重新 ARM。

## 9. 需要高精度个体量程时

旧的三动作校准仍保留为兼容模式：

```powershell
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input springvr `
  --springvr-retarget calibrated --springvr-sdk-root 'D:\yezq\Spring_SDK' --frames 0
```

该模式继续使用“张开 → 握拳 → 侧摆”流程和身份绑定校准文件。日常快速使用推荐保持默认 `direct`。
