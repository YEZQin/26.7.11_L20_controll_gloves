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

启动后会出现三个窗口：MuJoCo 的 L20 三维模型窗口、Qt 控制站，以及独立的“LinkerHand L20 相机与手部骨骼”窗口。相机画面也会同步显示在控制站第五页。物理摄像头和 MediaPipe 会立即工作；WSL/Pinocchio 在后台冷启动，通常需要 20–30 秒，期间独立窗口仍持续显示画面和 21 点骨骼。

独立相机窗口和“摄像头遥操”页的顶部会持续显示真实控制状态：
`DISARMED`、`ARMED`、`HOLD` 或 `ESTOP`。按以下顺序检查：

1. 等待状态显示 `WSL READY`，并确认 `capture` 帧率大于 0。
2. 将整只目标手放入画面，掌根和五个指尖都要可见；应看到 21 个点和 20 条骨骼线。
3. 状态必须为 `TRACKING`，且 `hand=right`/`hand=left` 与启动参数相同。
4. 第一帧有效控制数据到达后会自动显示绿色 `ARMED / 手势正在驱动仿真`，随后改变手指姿态，MuJoCo 模型应立即跟随。

画面按自拍方式镜像。`WRONG_HAND` 表示检测到的手别与 `--hand` 不一致：换另一只手，或用对应的 `--hand left/right` 重新启动。摄像头仿真默认自动武装；如需人工确认后再驱动，可加 `--no-camera-auto-arm`，再点击顶部“武装摄像头遥操”。

跟踪丢失、WSL 退出、输出超时或非有限数据会在 150 ms 内保持并解除武装。恢复识别后必须重新武装。按 MuJoCo 窗口中的 `q` 或关闭控制站退出，摄像头和 WSL 子进程会被回收。

## 视频和样例

```powershell
# 第一步：使用 dex-retargeting 官方左手视频做自动验收
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand left --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" --frames 120

# 第二步：可视化播放同一个视频；会弹出 MuJoCo、控制站和相机骨骼窗口
.\.venv\Scripts\python.exe -m l20_official camera-smoke --hand left --video ".upstream\dex-retargeting\example\vector_retargeting\data\human_hand_video.mp4" --frames 600 --show

# 第三步：切换到电脑摄像头
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input camera --camera 0
```

第一条命令是无窗口自动验收；第二条在执行同一条数据链的同时显示三个窗口。两条命令成功时返回退出码 0，并打印 `landmark_frames>0`、`command_frames>0` 和 `moved=true`；任一条件不满足会返回退出码 1。视频来自 [dexsuite/dex-retargeting 官方仓库](https://github.com/dexsuite/dex-retargeting)的 `example/vector_retargeting/data/human_hand_video.mp4`，本项目安装脚本已固定并检出其提交。`data\camera_landmarks_sample.jsonl` 另含左右手张开/弯曲的确定性 `21×3` 数据。

Windows 负责 OpenCV 摄像头和 Qt 窗口，WSL 只运行 Pinocchio/dex-retargeting 优化器；因此不需要在 WSL 终端中打开摄像头。若要单独检查 WSL，可在 Ubuntu 22.04 中执行：

```bash
cd /mnt/d/yezq/26.7.11_L20_controll
PYTHONPATH=src ./.wsl-camera/bin/python -m l20_official.wsl_retarget_service --validate --hand both
```

## 控制与真机边界

关键点先按 dex-retargeting 官方 MANO 约定归一化，再转换到人手掌局部坐标。10 条目标向量分别单位化、缩放到官方 L20 URDF 限位内最接近零位姿态的对应连杆长度，并旋转到由 URDF 正向运动学测得的机器人掌基；不使用固定相机轴交换或统一经验增益。官方样例的张开手方向用于消除人手与机器人中性方向差，15° 张开区间只抑制相机噪声，不是启动标定门槛。优化器也从该可达中性姿态启动，避免向量多解落入蜷缩局部解。完整 16 自由度优化器按关节名称返回结果，第一帧有效手势即可控制；官方 URDF 自动展开 5 个 mimic 关节。相机链路使用 `low_pass_alpha=0.35`，命令随后经官方 20 槽映射、30 Hz 仲裁、150 ms 看门狗和摄像头专用 `3000 raw-unit/s` 平滑器进入 MuJoCo；完整 0–255 行程约需 85 ms。手动、回放、普通数据手套、SpringVR 和 ROS2 占位输入仍保持 `600 raw-unit/s`，安全边界不变。

本分支没有 CAN/ROS2 真机写接口，界面持续显示 `HARDWARE OUTPUT DISABLED`。未来真机发布器应放在安全仲裁器之后，并要求单独、显式启用。

## 常见问题

- `camera dependencies are missing`：重新运行安装脚本。
- 模型 SHA-256 不匹配：删除 `assets\models\hand_landmarker.task` 后运行 `camera-model-install`。
- WSL 校验失败：先确认 `wsl -d Ubuntu-22.04` 可启动，再运行安装脚本。
- 没有单独弹出相机窗口：确认运行的是当前分支最新提交，并先运行 `python -m pytest tests/official/test_dashboard_qt.py -q`；camera 输入模式现在必须创建独立窗口。
- 画面正常但模型不动：先看顶部状态。`DISARMED` 时确认未使用 `--no-camera-auto-arm`，或点击顶部“武装摄像头遥操”；同时确认手别一致、状态为 `TRACKING` 且已显示 `WSL READY`。本分支没有开手标定门槛，第一帧有效优化结果即会自动武装。
- 启动后短时间显示 `WSL NOT READY`：首次冷启动约 20–30 秒；若超过 60 秒，运行 `camera-validate --hand both`。
- 抖动：保证掌根和指尖都清晰可见、避免强背光；不要绕过低通和现有安全平滑器。
