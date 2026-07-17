# SpringVR / Miiglove 手套 SDK 快速上手

本文根据本目录中的驱动文档、Miiglove 客户端、UnityPackage 源码、历史日志，以及当前电脑的 Windows 设备状态整理。

> 检查日期：2026-07-14。驱动结论只代表当前这台电脑；把本目录复制到其他电脑后，请重新执行“检查驱动”一节中的命令。

## 先看结论

- **当前电脑的接收器驱动已经安装完成，并且设备当前在线、状态正常。**
- Windows 当前识别到 `SpringVR`，硬件 ID 为 `USB\VID_7651&PID_7651\20873299324D`，设备状态为 `OK`，设备类别为 `libusb-win32 devices`。
- 当前实际绑定的是 `oem123.inf`、`libusb-win32 1.4.0.0`；内核服务 `libusb0` 正在运行。
- 本目录自带的旧驱动是 `libusb-win32 1.2.6.0`。当前系统中的驱动版本不同且更高，设备又处于正常状态，因此**无需重复运行驱动安装器**。
- **读取手套数据不强制使用 Unity。** 官方包给出的标准链路是：接收器由 Miiglove 客户端读取，客户端再发送 UDP 数据；Unity 示例只是 UDP 数据的一个接收和可视化程序。Python、C#、C++ 等也可以监听 UDP。
- 想最快看到手模随手套运动，使用 Unity 示例；只想获取四元数并做自己的程序，直接使用 UDP 即可。

```mermaid
flowchart LR
    A["手套"] -->|无线配对| B["SpringVR USB 接收器"]
    B -->|libusb-win32| C["Miiglove.2022.11.10 客户端"]
    C -->|UDP，示例监听 7655| D["Unity 示例"]
    C -->|UDP，示例监听 7655| E["Python / C# / C++ 自己的程序"]
```

## 文件夹里有什么

| 路径 | 用途 |
| --- | --- |
| `Miiglove.2022.11.10/Miiglove/Miiglove.2022.11.10.exe` | 厂家客户端。负责连接接收器、识别手套、显示/配置设备，并向外发送 UDP 数据。|
| `Miiglove.2022.11.10/Miiglove/Miiglove.2022.11.10_Data/Plugins/x86_64/SpringVR_Comm.dll` | 厂家的底层通信库。|
| `Miiglove.2022.11.10/Miiglove/User/Drivers/` | USB 驱动安装器、INF 文件和原始安装文档。|
| `Miiglove.2022.11.10/Miiglove/SpringVR_Comm/Log/` | 历史通信日志；排查 USB、UDP 和手套 ID 时使用。|
| `SpringVR_SDK_20221116_Unity2021.3.13.unitypackage` | Unity 2021.3.13 示例包，包含示例场景、模型和 UDP 解析源码。|

UnityPackage 中最重要的文件如下：

| Unity 导入后的路径 | 用途 |
| --- | --- |
| `Assets/NSpringVR/Scenes/SDK.unity` | 可以直接运行的示例场景。|
| `Assets/NSpringVR/Prefabs/SpringVR.prefab` | 预制体；其中 UDP 组件实际配置为 `BROADCAST / 0.0.0.0:7655`。|
| `Assets/NSpringVR/Scripts/CUdp.cs` | UDP 监听、校验和二进制数据解析。|
| `Assets/NSpringVR/Scripts/CModel.cs` | 将收到的关节四元数写到 Unity Humanoid 骨骼。|
| `Assets/NSpringVR/Scripts/DataType.cs` | 设备 ID 和命令枚举。|

## 1. 检查驱动

### 当前电脑的实测状态

本次检查得到：

```text
设备名称      SpringVR
设备状态      OK，Present
硬件 ID       USB\VID_7651&PID_7651\20873299324D
设备类别      libusb-win32 devices
驱动 INF      oem123.inf
驱动版本      1.4.0.0
内核服务      libusb0，Running
```

这已经同时满足“驱动在驱动仓库中”“驱动绑定到正确 VID/PID”“接收器当前在线”三个条件，所以不是仅仅把安装包放进了文件夹，而是已经真正安装成功。

设备管理器中应能在 **libusb-win32 devices** 下看到 **SpringVR**，且没有黄色感叹号。

也可以在 PowerShell 中执行：

```powershell
Get-PnpDevice -PresentOnly |
  Where-Object { $_.InstanceId -match 'VID_7651&PID_7651' } |
  Format-List Status, Class, FriendlyName, InstanceId, Problem
```

正确结果应包含 `Status : OK`、`FriendlyName : SpringVR`。

### 只有其他电脑未安装时才执行

1. 先插入 SpringVR USB 接收器。
2. 确保驱动安装器所在路径**不含中文**。
3. 以管理员身份运行：

   `Miiglove.2022.11.10/Miiglove/User/Drivers/SpringVR-USB-Driver.exe`

4. 在设备列表中选中 `SpringVR`；厂家文档截图中的 Vendor ID 和 Product ID 都是 `0x7651`。
5. 选择本目录中的 `usb_driver/SpringVR.inf`，执行 `Install Now...`。
6. 安装后重新插拔接收器，再用上面的 PowerShell 命令检查。

不要在当前这台已正常工作的电脑上为“保险”而覆盖驱动。目录内的 INF 是 2012 年的 1.2.6.0，而当前系统已使用 1.4.0.0。

## 2. 配对后最快看到手套数据

### 启动 Miiglove 客户端

1. 保持 USB 接收器已插入。
2. 运行：

   `Miiglove.2022.11.10/Miiglove/Miiglove.2022.11.10.exe`

3. 打开手套并按设备说明与接收器完成匹配。
4. 在 Miiglove 中确认出现对应设备 ID 和手别，例如 `ID 1 / 右手`。活动手指时，客户端中的手模或数值应变化。
5. 打开 **设置 → UDP**：

   - 开启“UDP 通信”；
   - 本机接收时，远程端 IP 可设为 `127.0.0.1` 或本机局域网 IP；
   - Unity 示例默认使用 `0.0.0.0:7655 (BROADCAST)` 监听，先保持这一默认配置；
   - 按项目需要选择世界/本地坐标空间。2022.11.10 的更新日志确认该版本在 UDP 设置中提供了坐标系选择。

旧客户端在这台机器上无法通过自动检查接口启动，因此上述按钮名称是根据客户端资源中的“UDP通信 开启/关闭”“本地端IP”“远程端SDK设置”“远程端IP”和厂家更新日志整理。若界面文字略有差异，以实际界面为准，不要修改接收器频段、信道、设备 ID 或校准参数。

### 使用 Unity 示例

1. 安装 Unity Hub，并使用 **Unity 2021.3.13**（通常为 `2021.3.13f1`）创建 3D 项目。其他 2021.3 LTS 小版本通常也可能工作，但先用包名指定版本最稳妥。
2. 在 Unity 中选择 **Assets → Import Package → Custom Package...**。
3. 导入根目录下的 `SpringVR_SDK_20221116_Unity2021.3.13.unitypackage`，保留全部资源。
4. 打开 `Assets/NSpringVR/Scenes/SDK.unity`。
5. 确认层级中的 `SpringVR/UDP` 对象挂有 `CUdp`；示例预制体的配置应为：

   ```text
   EUDP Mode: BROADCAST
   Local Ip Addr: 0.0.0.0
   ```

6. 保持 Miiglove 正在运行且 UDP 已开启，点击 Unity 的 Play。
7. 示例模型应随手套数据运动。模型上的 `CModel.E Id` 必须与 Miiglove 中的设备 ID 一致，例如手套是 ID 2，则模型也选择 `EId_2`。

在自己的 Unity 脚本中，可以从静态字典读取最新帧：

```csharp
using NSpringVR.NClient;
using NSpringVR.NSdk;
using UnityEngine;

public class ReadGlove : MonoBehaviour
{
    void Update()
    {
        if (!CUdp.mEId2CSdk.TryGetValue(EId.EId_1, out var frame))
            return;

        // Unity Quaternion 内存顺序为 x, y, z, w。
        Quaternion rightHand = frame.aRot[13];
        Quaternion rightIndexProximal = frame.aRot[21];
        Debug.Log($"counter={frame.ctr}, hand={rightHand}, index={rightIndexProximal}");
    }
}
```

## 3. 不用 Unity：直接监听 UDP

Unity 不是必需项。只要 Miiglove 客户端负责从 USB 接收器取数并打开 UDP，任何语言都可以接收它发出的二进制帧。

官方 `CUdp.cs` 定义的帧是 **1093 字节、小端序、1 字节对齐**：

| 偏移 | 类型 | 内容 |
| ---: | --- | --- |
| 0 | `byte` | 帧头 `0x76` |
| 1 | `byte` | 帧头 `0x51` |
| 2-3 | `uint16` | 总帧长，应为 `1093` |
| 4 | `byte` | 设备 ID |
| 5 | `byte` | ID 数量 |
| 6 | `byte` | 命令 |
| 7-11 | `5 bytes` | 保留字段 |
| 12-107 | `8 × Vector3` | 根节点和下肢位置，共 24 个 `float` |
| 108-319 | `53 × float` | 面部 BlendShape |
| 320-1087 | `48 × Quaternion` | 骨骼旋转，共 192 个 `float`；每个顺序为 `x,y,z,w` |
| 1088-1091 | `uint32` | 帧计数器 `ctr` |
| 1092 | `byte` | 帧尾，应为 `0xFF` |

最小 Python 3 接收示例：

```python
import socket
import struct

PORT = 7655
FRAME_SIZE = 1093
ROT_OFFSET = 320

# Unity 示例的关键手部骨骼索引
RIGHT_HAND = 13
RIGHT_FINGERS = range(18, 33)  # 拇指到小指，每指近/中/远三节
LEFT_HAND = 17
LEFT_FINGERS = range(33, 48)


def quaternion(frame: bytes, bone_index: int):
    """返回 (x, y, z, w)。"""
    return struct.unpack_from("<4f", frame, ROT_OFFSET + bone_index * 16)


sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(("0.0.0.0", PORT))
print(f"Listening on UDP 0.0.0.0:{PORT} ...")

while True:
    frame, sender = sock.recvfrom(2048)

    if len(frame) != FRAME_SIZE:
        print("ignored length:", len(frame), "from", sender)
        continue

    frame_length = struct.unpack_from("<H", frame, 2)[0]
    if frame[:2] != b"\x76\x51" or frame_length != len(frame) or frame[-1] != 0xFF:
        print("invalid frame from", sender)
        continue

    device_id = frame[4]
    command = frame[6]
    counter = struct.unpack_from("<I", frame, 1088)[0]
    right_hand = quaternion(frame, RIGHT_HAND)
    right_index_proximal = quaternion(frame, 21)

    print(
        f"id={device_id} cmd={command} ctr={counter} "
        f"right_hand={right_hand} right_index_proximal={right_index_proximal}"
    )
```

如果只做手套应用，常用旋转索引是：

- 右手掌 `13`；右手五指 `18-32`。
- 左手掌 `17`；左手五指 `33-47`。
- 每根手指按“近节、中节、远节”排列，顺序是拇指、食指、中指、无名指、小指。

`aRot[0-47]` 的完整顺序在 `CUdp.cs` 注释和 `CModel.cs` 中。示例在索引 `9` 上实际绑定的是 Unity 的 `Neck`，尽管源码注释写的是“头”，开发自己的骨架映射时要注意这个差异。

### 能不能绕过 Miiglove，直接读取 USB？

理论上可以使用 `SpringVR_Comm.dll` 和 `libusb0.dll` 直接访问接收器，但本目录**没有提供 C/C++ 头文件、导出函数说明或完整 USB 帧协议文档**。客户端元数据中能看到 `SpringVR_Comm_GetQuats`、`SpringVR_Comm_GetData` 等函数名，但仅有名字不足以安全调用。

因此推荐：

- 快速开发：`Miiglove.exe → UDP → 你的程序`；
- Unity 可视化：`Miiglove.exe → UDP → 官方 Unity 示例`；
- 必须直连 USB：向厂家索取与此 DLL 版本匹配的头文件、调用约定、结构体定义和示例工程后再做。

## 4. 常见问题排查

### Miiglove 显示“无 USB”或找不到接收器

1. 先运行驱动检查命令，必须看到 `SpringVR / OK`。
2. 换一个电脑本机 USB 口，暂时不要使用无供电 Hub。
3. 关闭其他可能独占 `SpringVR_Comm.dll` 或接收器的程序。
4. 查看最新的 `Miiglove.2022.11.10/Miiglove/SpringVR_Comm/Log/Log_*.txt`，搜索：

   - `USB initialized failed, because of "No USB"`：客户端未打开接收器；
   - `SpringVR communication initialized successfully`：通信层启动成功；
   - `EPart_RHand` / `EPart_LHand`：已经识别到右手/左手设备。

本目录现有日志是 2022 年留下的历史记录，不能代表当前运行状态。其中 `Log_4.txt` 曾成功通过 UDP 识别 `EId_2 / EPart_RHand`；`Log_1-3.txt` 曾出现过 `No USB`。排查时以新运行产生的最新日志为准。

### 客户端能看到手套，但 Unity/Python 没数据

1. 确认 Miiglove 的 UDP 通信已开启。
2. 先监听 `0.0.0.0:7655`；官方预制体实际就是这个配置。
3. 检查 UDP 端口是否已被其他程序占用：

   ```powershell
   Get-NetUDPEndpoint |
     Where-Object { $_.LocalPort -ge 7652 -and $_.LocalPort -le 7655 }
   ```

4. 确认防火墙允许 Miiglove 和 Unity/Python 的 UDP 通信。
5. 同机通信优先使用 `127.0.0.1`；跨电脑时填写运行接收程序那台电脑的局域网 IPv4 地址，并保证两台电脑网络互通。
6. 官方源码还定义了 `SDK=7652`、`MAYA=7653`、`CUSTOM=7654`、`BROADCAST=7655`。本包的 `SpringVR.prefab` 明确选用 `BROADCAST=7655`；如果你在 Miiglove 中关闭了广播而只开启 SDK/CUSTOM，则接收端口也要与客户端实际开启的模式一致。
7. Unity 模型的 `EId` 要与手套 ID 相同，否则 UDP 已收到数据，模型也不会更新。

### 收到 UDP，但数据不合理

- 必须按小端序解析，并保持结构体 1 字节对齐。
- 帧必须正好为 1093 字节，帧头为 `76 51`，帧尾为 `FF`。
- 四元数顺序是 `x, y, z, w`，不是 `w, x, y, z`。
- 确认 Miiglove 与接收端选择了期望的世界/本地坐标空间。
- 先观察 `ctr` 是否持续递增；持续递增说明数据流正常，问题通常在骨骼索引或坐标系转换。

## 推荐的第一次验证顺序

1. 在设备管理器确认 `SpringVR` 状态正常。
2. 启动 Miiglove，确认它能显示手套 ID 和左右手。
3. 活动手指，确认 Miiglove 内的手模发生变化。
4. 在设置中开启 UDP。
5. 先运行上面的 Python 接收示例，确认 `ctr` 增长且四元数变化。
6. 再导入 UnityPackage、打开 `SDK.unity` 并运行示例。
7. 最后把 `CUdp.cs` 的接收结果接入自己的模型或业务逻辑。

