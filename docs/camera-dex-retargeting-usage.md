# L20 摄像头遥操使用说明

本分支使用电脑摄像头、MediaPipe 21 点手骨骼和 `dex-retargeting`，实时控制仓库内官方 LinkerHand L20 URDF/MuJoCo 模型。它只控制手指，不移动手腕或掌根，并始终禁用真机输出。

## 首次安装与验证

```powershell
powershell -ExecutionPolicy Bypass -File scripts\setup_camera_wsl.ps1
.\.venv\Scripts\python.exe -m l20_official camera-validate --hand both
```

脚本校验 dex-retargeting 固定提交，在 WSL 安装 CPU 优化环境，在 Windows 安装 MediaPipe/OpenCV，并下载、校验官方手部模型。首次安装约下载 2 GB。左右手均显示 `camera=true mediapipe=true wsl=true q16=16` 后即可运行。

## 启动

```powershell
# 右手、默认摄像头
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input camera --camera 0

# 左手、第二个摄像头
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input camera --camera 1
```

进入“摄像头遥操”页，确认画面上有 21 个点、20 条骨骼线且显示 `WSL READY`，再在“遥操作与诊断”页点击“武装遥操”。画面按自拍方式镜像；手别不匹配时只显示、不控制。

跟踪丢失、WSL 退出、输出超时或非有限数据会在 150 ms 内保持并解除武装。恢复识别后必须重新武装。按 MuJoCo 窗口中的 `q` 或关闭控制站退出，摄像头和 WSL 子进程会被回收。

## 视频和样例

```powershell
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand right --video D:\data\right_hand.mp4 --frames 300
```

`data\camera_landmarks_sample.jsonl` 含左右手张开/弯曲的确定性 `21×3` 样例。原有手套、回放、触觉和手动控制命令保持不变。

## 控制与真机边界

关键点经腕坐标归一化后送入 WSL；优化器按名称返回 16 个独立 L20 关节弧度，官方 URDF 自动展开 5 个 mimic 关节。命令随后经官方 20 槽映射、30 Hz 仲裁、150 ms 看门狗和 `600 raw-unit/s` 平滑器进入 MuJoCo。

本分支没有 CAN/ROS2 真机写接口，界面持续显示 `HARDWARE OUTPUT DISABLED`。未来真机发布器应放在安全仲裁器之后，并要求单独、显式启用。

## 常见问题

- `camera dependencies are missing`：重新运行安装脚本。
- 模型 SHA-256 不匹配：删除 `assets\models\hand_landmarker.task` 后运行 `camera-model-install`。
- WSL 校验失败：先确认 `wsl -d Ubuntu-22.04` 可启动，再运行安装脚本。
- 画面正常但模型不动：确认手别一致、状态为 `TRACKING`，并点击“武装遥操”。
- 抖动：保证掌根和指尖都清晰可见、避免强背光；不要绕过低通和现有安全平滑器。
