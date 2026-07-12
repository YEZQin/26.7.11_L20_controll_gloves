# 官方 L20 遥操与传感 GUI 使用说明

## 安装与启动

在项目根目录打开 PowerShell：

```powershell
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1
.\.venv\Scripts\python.exe -m l20_official validate --hand both
.\.venv\Scripts\python.exe -m l20_official gui --hand right
```

最后一条命令会同时打开 MuJoCo 模型窗口和 Qt 控制站。控制站有四页：

- “关节控制”：官方 20 槽滑块，11–14 保留槽不可编辑；
- “触觉传感”：五个 `12×6` 指尖热图和质量曲线；
- “原始轨迹”：四组 0–255 点线轨迹；
- “遥操作与诊断”：映射、武装、保持、急停和输入状态。

关闭控制站或在 MuJoCo 窗口按 `Q` 会结束；按 `E` 急停。程序只驱动仿真。

## 样例回放

```powershell
.\.venv\Scripts\python.exe -m l20_official glove-replay data\glove_sample.jsonl --hand right --frames 2500

.\.venv\Scripts\python.exe -m l20_official gui --hand right `
  --input replay --replay-path data\glove_sample.jsonl `
  --tactile replay --tactile-replay-path data\tactile_sample.jsonl `
  --frames 600
```

`glove_sample.jsonl` 保存原始 20 关节数据；`tactile_sample.jsonl` 保存五个指尖矩阵。掌心显示“无数据”，不会把 SDK 的占位 0 当成真实压力。

## 实时数据手套 UDP

```powershell
.\.venv\Scripts\python.exe -m l20_official gui --hand right --input glove --glove-port 15020
```

向 `127.0.0.1:15020` 发送 UTF-8 JSON：

```json
{"timestamp":1.25,"sequence":7,"hand":"right","mode":"command20","joints":[255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255],"palm_pose":[0,0,0,0,0,0,1]}
```

`sequence` 必须递增，`joints` 必须是 20 个有限数，11–14 槽会强制为 255。`palm_pose` 只记录，不移动固定掌部。连续控制最多 30 Hz，仿真目标再以 `600 raw-unit/s` 平滑；150 ms 无新帧会保持并解除武装，恢复前点击“武装遥操”。

## ROS2 与真机边界

可选桥接 Topic 与官方 SDK 一致：

- `/cb_{hand}_hand_control_cmd`、`/cb_{hand}_hand_control_cmd_arc`；
- `/cb_{hand}_hand_matrix_touch`、`/cb_{hand}_hand_matrix_touch_mass`；
- 唯一输出 `/cb_{hand}_hand_state_sim`，仅表示仿真状态。

桥接器不会创建硬件命令发布器。官方 SDK 没有可复用的 L20 相机 Topic/格式，因此仅保留 `VisionSource`，不伪造相机画面。

## 官方依据

- SDK commit：`5f4f36c660843f7fc26990348d49b402ed9fac48`；
- 模型 commit：`539f03b2a96bd1456db0b5ff2abeee14326207d2`；
- 映射：槽 5 → `thumb_joint0`，槽 10 → `thumb_joint1`，槽 0 → `thumb_joint2`，槽 15 → `thumb_joint3`；
- 旧 `linkerhand-sim` 的拇指槽 5/10 冲突仅显示为诊断，不会静默启用；
- L20 `base_link` 固定，无掌部执行器；无 CAN、RS485、EtherCAT 输出。

开发验证：

```powershell
$env:QT_QPA_PLATFORM='offscreen'
.\.venv\Scripts\python.exe -m pytest -q
```
