# L20 可见摄像头遥操修正设计

## 目标

启动 `gui --input camera` 后立即弹出独立相机窗口，持续显示镜像画面、MediaPipe 21 点骨骼和诊断状态；WSL/Pinocchio 在后台启动，不能阻塞预览。相同处理链必须支持在线视频样例文件和物理摄像头，并给出可机器判定的手数据与 L20 运动结果。

## 已确认根因

当前 GUI 仅把相机画面放在控制站第五个标签页，没有创建独立窗口。`run_camera_worker` 又在第一帧之前同步调用 `DexRetargetClient.start()`；本机冷启动约 20–33 秒，因此这段时间没有采集、骨骼或预览。用户日志中 MediaPipe 首次关键点警告比初始化晚 32.7 秒，与这条阻塞路径一致。

## 架构

- Windows 进程继续负责 OpenCV 摄像头/视频、MediaPipe 和 Qt；普通 WSL 不直接拥有 Windows 摄像头。
- Qt 控制站在 camera 输入模式下同时创建一个独立 `CameraPreviewWindow`。同一 `CameraDisplayFrame` 同时更新控制站标签页和独立窗口，不重复打开摄像头。
- 摄像头工作进程先启动采集和 MediaPipe，再调用 `DexRetargetClient.start_background()`。优化器未就绪时输出 `OPTIMIZER_STARTING` 预览；就绪后才发送 21×3 MANO 数据并接收 q16。
- `DexRetargetClient` 暴露真实 `ready` 状态；后台启动异常写入 `last_error`，关闭时能中断等待并回收 WSL 进程。
- `camera-smoke --video ...` 输出 `landmark_frames`、`command_frames` 和 `moved`。`gui --camera <video> --camera-auto-arm` 提供可视化视频演示。

## 数据和验收

样例使用 `dexsuite/dex-retargeting` 固定提交 `3f56141bc8bd2760d5e452e382937269554ebb21` 自带的 `example/vector_retargeting/data/human_hand_video.mp4`。该视频先验证 MediaPipe 手数据、dex-retargeting q16 和 MuJoCo 运动，再以 `--camera 0` 验证物理摄像头。

通过条件：独立窗口在 WSL 就绪前可见并刷新；视频测试报告关键点帧和控制帧均大于零且 `moved=true`；物理摄像头报告 `capture>0`，匹配手别时产生关键点和控制帧；真机输出始终禁用。

## 安全和错误处理

优化器未就绪、手别错误、跟踪丢失、视频结束或 WSL 异常时只显示、不发送新命令；仲裁器继续保持 150 ms 看门狗、解除武装和变化率限制。后台启动不得产生未捕获线程异常，关闭任一主 GUI 后必须回收相机和 WSL 子进程。
