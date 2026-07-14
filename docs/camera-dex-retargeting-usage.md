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
Set-Location 'D:\yezq\26.7.11_L20_controll'

# 右手、默认摄像头
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input camera --camera 0

# 左手、第二个摄像头
.\.venv\Scripts\python.exe -m l20_official gui --hand left --input camera --camera 1
```

启动后会出现两个窗口：MuJoCo 的 L20 三维模型窗口，以及 Qt 控制站。相机画面位于控制站的第五页“摄像头遥操”，不是第三个独立弹窗。WSL/Pinocchio 冷启动通常需要 20–30 秒，这段时间窗口仍可操作。

进入“摄像头遥操”页后按以下顺序操作：

1. 等待状态显示 `WSL READY`，并确认 `capture` 帧率大于 0。
2. 将整只目标手放入画面，掌根和五个指尖都要可见；应看到 21 个点和 20 条骨骼线。
3. 状态必须为 `TRACKING`，且 `hand=right`/`hand=left` 与启动参数相同。
4. 点击本页底部的“武装摄像头遥操”，随后改变手指姿态，MuJoCo 模型才会跟随。

画面按自拍方式镜像。`WRONG_HAND` 表示检测到的手别与 `--hand` 不一致：换另一只手，或用对应的 `--hand left/right` 重新启动。未点击武装按钮时，识别和骨骼显示正常，但模型有意保持不动。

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
- 没有单独弹出相机窗口：这是正常设计；在 Qt 控制站点击第五页“摄像头遥操”。
- 画面正常但模型不动：确认手别一致、状态为 `TRACKING`，并点击本页的“武装摄像头遥操”。
- 启动后短时间显示 `WSL NOT READY`：首次冷启动约 20–30 秒；若超过 60 秒，运行 `camera-validate --hand both`。
- 抖动：保证掌根和指尖都清晰可见、避免强背光；不要绕过低通和现有安全平滑器。
